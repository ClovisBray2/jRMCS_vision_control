#include <array>
#include <cerrno>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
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
    explicit ArrowKeys(const std::string& path)
        : fd_(::open(path.c_str(), O_RDONLY | O_CLOEXEC)) {
        if (fd_ < 0)
            throw std::system_error(errno, std::generic_category(), "Cannot open keyboard " + path);
    }

    ArrowKeys(const ArrowKeys&) = delete;
    ArrowKeys& operator=(const ArrowKeys&) = delete;
    ~ArrowKeys() { ::close(fd_); }

    std::optional<int> direction() const {
        constexpr auto kWordBits = std::numeric_limits<unsigned long>::digits;
        std::array<unsigned long, KEY_DOWN / kWordBits + 1> pressed{};
        if (::ioctl(fd_, EVIOCGKEY(sizeof(pressed)), pressed.data()) < 0)
            return std::nullopt;

        const auto is_pressed = [&pressed](int key) {
            return (pressed[key / kWordBits] & (1UL << (key % kWordBits))) != 0;
        };
        return static_cast<int>(is_pressed(KEY_UP)) - static_cast<int>(is_pressed(KEY_DOWN));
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
        , angle_pid_{controller::pid::make_pid_calculator(*this, "angle_pid.")}
        , speed_pid_{controller::pid::make_pid_calculator(*this, "speed_pid.")}
        , command_{create_partner_component<Command>(get_component_name() + "_command", *this)}
        , motor_{
              *this, *command_, "/gm6020",
              device::DjiMotor::Config{device::DjiMotor::Type::kGM6020Voltage, 4}
                  .enable_multi_turn_angle()}
        , board_{*this, get_parameter("board_serial").as_string()} {
        angle_pid_.output_min = -kJogVelocity;
        angle_pid_.output_max = kJogVelocity;
        register_output("/gm6020/control_torque", control_torque_, 0.0);
    }

    void update() override {
        motor_.update_status();

        auto direction = keyboard_.direction();
        if (!direction)
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Cannot read arrow keys");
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
                                         : *direction * kJogVelocity;
        *control_torque_ = speed_pid_.update(target_velocity - motor_.velocity());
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

    void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
        if (can == Spec::kCans.kCan1 && !data.is_extended_can_id && !data.is_remote_transmission)
            motor_.match_then_store_status(data.can_id, data.can_data);
    }

    void command_update() {
        auto packet = device::CanPacket8{0};
        packet << motor_;
        board_.start_transmit().can_transmit(
            Spec::kCans.kCan1, {.can_id = motor_.send_id(), .can_data = packet.as_bytes()});
    }

    static constexpr double kJogVelocity = 100.0 / 60.0 * 2.0 * std::numbers::pi;

    ArrowKeys keyboard_;
    controller::pid::PidCalculator angle_pid_;
    controller::pid::PidCalculator speed_pid_;
    std::optional<int> last_direction_;
    double hold_angle_ = 0.0;
    OutputInterface<double> control_torque_;
    std::shared_ptr<Command> command_;
    device::DjiMotor motor_;
    librmcs::board::CBoard board_;
};

} // namespace rmcs_core::hardware

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::MiniInfantry1, rmcs_executor::Component)
