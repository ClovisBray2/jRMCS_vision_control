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
            // 交换 KEY_UP 和 KEY_DOWN 可反转 4 号电机的按键方向。
            .vertical =
                static_cast<int>(is_pressed(KEY_UP)) - static_cast<int>(is_pressed(KEY_DOWN)),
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
    , public rclcpp::Node
    , private librmcs::board::CBoard::Callback {
public:
    MiniInfantry1()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , keyboard_{get_parameter("keyboard_device").as_string()}
        , command_{create_partner_component<Command>(get_component_name() + "_command", *this)}
        , motor_4_{*this, *command_, "/gm6020", "", 4}
        , motor_2_{*this, *command_, "/gm6020_2", "motor_2.", 2}
        , board_{*this, get_parameter("board_serial").as_string()} {}

    void update() override {
        const auto [vertical, horizontal] = keyboard_.directions();
        if (!vertical)
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Cannot read arrow keys");
        motor_4_.update(vertical);
        motor_2_.update(horizontal);
    }

private:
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

    void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
        if (can != Spec::kCans.kCan1 || data.is_extended_can_id || data.is_remote_transmission)
            return;
        if (!motor_4_.motor().match_then_store_status(data.can_id, data.can_data))
            motor_2_.motor().match_then_store_status(data.can_id, data.can_data);
    }

    void command_update() {
        auto packet = device::CanPacket8{0};
        packet << motor_4_.motor() << motor_2_.motor();
        board_.start_transmit().can_transmit(
            Spec::kCans.kCan1,
            {.can_id = motor_4_.motor().send_id(), .can_data = packet.as_bytes()});
    }

    ArrowKeys keyboard_;
    std::shared_ptr<Command> command_;
    MotorControl motor_4_;
    MotorControl motor_2_;
    librmcs::board::CBoard board_;
};

} // namespace rmcs_core::hardware

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::MiniInfantry1, rmcs_executor::Component)
