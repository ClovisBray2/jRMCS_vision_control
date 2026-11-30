#include <array>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>

#include <fcntl.h>
#include <librmcs/board/c_board.hpp>
#include <linux/input.h>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rmcs_executor/component.hpp>
#include <sys/ioctl.h>
#include <unistd.h>

#include "controller/pid/pid_calculator.hpp"
#include "hardware/device/can_packet.hpp"
#include "hardware/device/dji_motor.hpp"

namespace rmcs_core::hardware {

namespace {

class ArrowKeys {
public:
    struct Directions {
        std::optional<int> vertical;
        std::optional<int> horizontal;
    };

    explicit ArrowKeys(const std::string& path)
        : fd_(::open(path.c_str(), O_RDONLY | O_CLOEXEC)) {
        if (fd_ < 0)
            throw std::system_error(errno, std::generic_category(), "Cannot open keyboard " + path);
    }

    ArrowKeys(const ArrowKeys&) = delete;
    ArrowKeys& operator=(const ArrowKeys&) = delete;
    ~ArrowKeys() { ::close(fd_); }

    Directions directions() const {
        constexpr auto kWordBits = std::numeric_limits<unsigned long>::digits;
        std::array<unsigned long, KEY_DOWN / kWordBits + 1> pressed{};
        if (::ioctl(fd_, EVIOCGKEY(sizeof(pressed)), pressed.data()) < 0)
            return {};

        const auto is_pressed = [&pressed](int key) {
            return (pressed[key / kWordBits] & (1UL << (key % kWordBits))) != 0;
        };
        return {
            // 交换 KEY_UP 和 KEY_DOWN 可反转 1 号电机的按键方向。
            .vertical =
                static_cast<int>(is_pressed(KEY_DOWN)) - static_cast<int>(is_pressed(KEY_UP)),
            .horizontal =
                static_cast<int>(is_pressed(KEY_LEFT)) - static_cast<int>(is_pressed(KEY_RIGHT)),
        };
    }

private:
    int fd_;
};

} // namespace

class MiniInfantry1
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    MiniInfantry1()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , board_mode_{read_board_mode(*this)}
        , keyboard_{get_parameter("keyboard_device").as_string()}
        , command_{create_partner_component<Command>(get_component_name() + "_command", *this)}
        , motor_1_{*this, *command_, "/gm6020", "", 1}
        , motor_2_{*this, *command_, "/gm6020_2", "motor_2.", 2} {
        const auto serial_1 = get_parameter_or("board_serial", std::string{});
        const auto serial_2 = get_parameter_or("motor_2.board_serial", std::string{});
        if (board_mode_ == BoardMode::kBoth && !serial_2.empty()
            && (serial_1.empty() || serial_1 == serial_2))
            throw std::invalid_argument(
                "Two C boards require distinct board_serial and motor_2.board_serial values");

        const bool shared_board = board_mode_ == BoardMode::kBoth && serial_2.empty();
        if (board_mode_ != BoardMode::kBoard2)
            board_1_ = std::make_unique<CanBoard>(
                serial_1, motor_1_.motor(), shared_board ? &motor_2_.motor() : nullptr);
        if (board_mode_ != BoardMode::kBoard1 && !shared_board)
            board_2_ = std::make_unique<CanBoard>(serial_2, motor_2_.motor());
    }

    void update() override {
        const auto [vertical, horizontal] = keyboard_.directions();
        if (!vertical)
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Cannot read arrow keys");
        if (board_mode_ != BoardMode::kBoard2) {
            motor_1_.update(vertical);
            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 2000, "GM6020 ID 1 CAN1 feedback: %s",
                motor_1_.motor().alive() ? "0x205 received" : "no recent 0x205");
        }
        if (board_mode_ != BoardMode::kBoard1) {
            motor_2_.update(horizontal);
            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 2000, "GM6020 ID 2 CAN1 feedback: %s",
                motor_2_.motor().alive() ? "0x206 received" : "no recent 0x206");
        }
    }

private:
    enum class BoardMode { kBoth, kBoard1, kBoard2 };

    static BoardMode read_board_mode(rclcpp::Node& node) {
        const auto mode = node.get_parameter_or("board_mode", std::string{"both"});
        if (mode == "both")
            return BoardMode::kBoth;
        if (mode == "board1")
            return BoardMode::kBoard1;
        if (mode == "board2")
            return BoardMode::kBoard2;
        throw std::invalid_argument("board_mode must be both, board1, or board2: " + mode);
    }

    class Command : public rmcs_executor::Component {
    public:
        explicit Command(MiniInfantry1& hardware)
            : hardware_(hardware) {}

        void update() override { hardware_.command_update(); }

    private:
        MiniInfantry1& hardware_;
    };

    class MotorControl {
    public:
        MotorControl(
            MiniInfantry1& hardware, Command& command, const std::string& interface_prefix,
            const std::string& parameter_prefix, std::uint8_t id)
            : jog_velocity_{read_jog_velocity(hardware, parameter_prefix + "target_speed_rpm")}
            , angle_pid_{controller::pid::make_pid_calculator(
                  hardware, parameter_prefix + "angle_pid.", 6.0, 0.0, 0.0)}
            , speed_pid_{controller::pid::make_pid_calculator(
                  hardware, parameter_prefix + "speed_pid.", 0.08, 0.0006, 0.0)}
            , motor_{
                  hardware, command, interface_prefix,
                  device::DjiMotor::Config{device::DjiMotor::Type::kGM6020Voltage, id}
                      .enable_multi_turn_angle()} {
            angle_pid_.output_min = -jog_velocity_;
            angle_pid_.output_max = jog_velocity_;
            if (!(speed_pid_.output_min <= speed_pid_.output_max))
                throw std::invalid_argument(
                    parameter_prefix + "speed_pid.output_min must be <= output_max");
            hardware.register_output(interface_prefix + "/control_torque", control_torque_, 0.0);
        }

        void update(std::optional<int> direction) {
            motor_.update_status();
            if (!motor_.alive())
                direction.reset();

            if (direction != last_direction_) {
                angle_pid_.reset();
                speed_pid_.reset();
                hold_angle_ = motor_.angle();
                last_direction_ = direction;
            }

            if (!direction) {
                *control_torque_ = 0.0;
                return;
            }

            const double target_velocity = *direction == 0
                                             ? angle_pid_.update(hold_angle_ - motor_.angle())
                                             : *direction * jog_velocity_;
            *control_torque_ = speed_pid_.update(target_velocity - motor_.velocity());
        }

        device::DjiMotor& motor() { return motor_; }

    private:
        static double read_jog_velocity(rclcpp::Node& node, const std::string& parameter_name) {
            if (!node.has_parameter(parameter_name))
                node.declare_parameter<double>(parameter_name, 100.0);

            const auto speed = node.get_parameter(parameter_name);
            const double rpm = speed.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER
                                 ? static_cast<double>(speed.as_int())
                                 : speed.as_double();
            const double velocity = rpm * (2.0 * std::numbers::pi / 60.0);
            if (!std::isfinite(velocity) || velocity <= 0.0)
                throw std::invalid_argument(parameter_name + " must be finite and positive");
            return velocity;
        }

        const double jog_velocity_;
        controller::pid::PidCalculator angle_pid_;
        controller::pid::PidCalculator speed_pid_;
        std::optional<int> last_direction_;
        double hold_angle_ = 0.0;
        OutputInterface<double> control_torque_;
        device::DjiMotor motor_;
    };

    class CanBoard final : public librmcs::board::CBoard::Callback {
    public:
        CanBoard(
            std::string_view serial, device::DjiMotor& motor,
            device::DjiMotor* shared_motor = nullptr)
            : motor_{motor}
            , shared_motor_{shared_motor}
            , board_{*this, serial} {}

        void command_update() {
            // The GM6020 voltage frame sends zero for every slot without an assigned motor.
            auto packet = device::CanPacket8{0};
            packet << motor_;
            if (shared_motor_)
                packet << *shared_motor_;
            board_.start_transmit().can_transmit(
                Spec::kCans.kCan1, {.can_id = motor_.send_id(), .can_data = packet.as_bytes()});
        }

    private:
        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (can != Spec::kCans.kCan1 || data.is_extended_can_id || data.is_remote_transmission)
                return;
            if (!motor_.match_then_store_status(data.can_id, data.can_data) && shared_motor_)
                shared_motor_->match_then_store_status(data.can_id, data.can_data);
        }

        device::DjiMotor& motor_;
        device::DjiMotor* shared_motor_;
        librmcs::board::CBoard board_;
    };

    void command_update() {
        if (board_1_)
            board_1_->command_update();
        if (board_2_)
            board_2_->command_update();
    }

    const BoardMode board_mode_;
    ArrowKeys keyboard_;
    std::shared_ptr<Command> command_;
    MotorControl motor_1_;
    MotorControl motor_2_;
    std::unique_ptr<CanBoard> board_1_;
    std::unique_ptr<CanBoard> board_2_;
};

} // namespace rmcs_core::hardware

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::MiniInfantry1, rmcs_executor::Component)
