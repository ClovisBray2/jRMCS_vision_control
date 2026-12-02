#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

#include <eigen3/Eigen/Geometry>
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

enum class ChassisMotion : std::size_t { kHold, kForward, kBackward, kLeft, kRight };

double read_number_parameter(rclcpp::Node& node, const std::string& name, double default_value) {
    if (!node.has_parameter(name))
        node.declare_parameter<double>(name, default_value);
    const auto value = node.get_parameter(name);
    return value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER
             ? static_cast<double>(value.as_int())
             : value.as_double();
}

class Keyboard {
public:
    struct State {
        std::optional<int> vertical;
        std::optional<int> horizontal;
        std::optional<int> space;
        std::optional<ChassisMotion> chassis_motion;
    };

    explicit Keyboard(const std::string& path)
        : fd_(::open(path.c_str(), O_RDONLY | O_CLOEXEC)) {
        if (fd_ < 0)
            throw std::system_error(errno, std::generic_category(), "Cannot open keyboard " + path);
    }

    Keyboard(const Keyboard&) = delete;
    Keyboard& operator=(const Keyboard&) = delete;
    ~Keyboard() { ::close(fd_); }

    State read() const {
        constexpr auto kWordBits = std::numeric_limits<unsigned long>::digits;
        std::array<unsigned long, KEY_DOWN / kWordBits + 1> pressed{};
        if (::ioctl(fd_, EVIOCGKEY(sizeof(pressed)), pressed.data()) < 0)
            return {};

        const auto is_pressed = [&pressed](int key) {
            return (pressed[key / kWordBits] & (1UL << (key % kWordBits))) != 0;
        };

        constexpr std::array chassis_keys{
            std::pair{KEY_W, ChassisMotion::kForward}, std::pair{KEY_S, ChassisMotion::kBackward},
            std::pair{KEY_A, ChassisMotion::kLeft}, std::pair{KEY_D, ChassisMotion::kRight}};
        auto chassis_motion = ChassisMotion::kHold;
        for (const auto& [key, motion] : chassis_keys) {
            if (!is_pressed(key))
                continue;
            if (chassis_motion != ChassisMotion::kHold) {
                chassis_motion = ChassisMotion::kHold;
                break;
            }
            chassis_motion = motion;
        }

        return {
            // 交换 KEY_UP 和 KEY_DOWN 可反转 1 号电机的按键方向。
            .vertical =
                static_cast<int>(is_pressed(KEY_DOWN)) - static_cast<int>(is_pressed(KEY_UP)),
            .horizontal =
                static_cast<int>(is_pressed(KEY_LEFT)) - static_cast<int>(is_pressed(KEY_RIGHT)),
            .space = static_cast<int>(is_pressed(KEY_SPACE)),
            .chassis_motion = chassis_motion,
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
        , yaw_follow_{read_yaw_follow(*this)}
        , keyboard_{get_parameter("keyboard_device").as_string()}
        , command_{create_partner_component<Command>(get_component_name() + "_command", *this)}
        , motor_1_{*this, *command_, "/gm6020", "", 1}
        , motor_2_{*this,       *command_,
                   "/gm6020_2", "motor_2.",
                   2,           yaw_follow_ ? yaw_follow_->zero_encoder_count.value_or(0) : 0} {
        const auto serial_1 = get_parameter_or("board_serial", std::string{});
        const auto serial_2 = get_parameter_or("motor_2.board_serial", std::string{});
        if (board_mode_ == BoardMode::kBoth && !serial_2.empty()
            && (serial_1.empty() || serial_1 == serial_2))
            throw std::invalid_argument(
                "Two C boards require distinct board_serial and motor_2.board_serial values");

        if (board_mode_ != BoardMode::kBoard1 && get_parameter_or("m2006.enabled", false)) {
            if (serial_2.empty())
                throw std::invalid_argument("m2006.enabled requires motor_2.board_serial");

            const auto can_id = get_parameter_or("m2006.can_id", std::int64_t{5});
            // ID 6 would share both the feedback ID and the command slot with GM6020 ID 2.
            if (can_id != 5 && can_id != 7 && can_id != 8)
                throw std::invalid_argument("m2006.can_id must be 5, 7, or 8 on C board 2 CAN1");
            auto config = device::DjiMotor::Config{
                device::DjiMotor::Type::kM2006, static_cast<std::uint8_t>(can_id)};
            config.set_raw_command_max(10000); // C610 command value for 10 A.
            if (get_parameter_or("m2006.reversed", false))
                config.set_reversed();

            motor_m2006_.emplace(
                *this, *command_, "/m2006", "m2006.", config,
                read_number_parameter(*this, "m2006.target_speed_rpm", 50.0));
            motor_m2006_->set_torque_limit(*this, "m2006.torque_limit_nm", 0.3);
        }

        if (board_mode_ != BoardMode::kBoard1 && get_parameter_or("chassis.enabled", false)) {
            if (serial_2.empty())
                throw std::invalid_argument("chassis.enabled requires motor_2.board_serial");
            chassis_.emplace(*this, *command_);
            if (yaw_follow_ && !yaw_follow_->zero_encoder_count)
                RCLCPP_WARN(
                    get_logger(),
                    "Chassis translation waits for chassis.yaw_follow.zero_encoder_count. "
                    "Align the gimbal with the chassis front and read the yaw encoder log.");
        }

        const bool shared_board = board_mode_ == BoardMode::kBoth && serial_2.empty();
        if (board_mode_ != BoardMode::kBoard2)
            board_1_ = std::make_unique<CanBoard>(
                serial_1, motor_1_.motor(), shared_board ? &motor_2_.motor() : nullptr);
        if (board_mode_ != BoardMode::kBoard1 && !shared_board)
            board_2_ = std::make_unique<CanBoard>(
                serial_2, motor_2_.motor(), motor_m2006_ ? &motor_m2006_->motor() : nullptr,
                chassis_ ? &*chassis_ : nullptr);
    }

    void update() override {
        const auto [vertical, horizontal, space, chassis_motion] = keyboard_.read();
        const auto& yaw_motor = motor_2_.motor();
        if (!vertical)
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Cannot read keyboard");
        if (board_mode_ != BoardMode::kBoard2) {
            motor_1_.update(vertical);
            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 2000, "GM6020 ID 1 CAN1 feedback: %s",
                motor_1_.motor().alive() ? "0x205 received" : "no recent 0x205");
        }
        if (board_mode_ != BoardMode::kBoard1) {
            motor_2_.update(horizontal);
            if (yaw_motor.alive())
                RCLCPP_INFO_THROTTLE(
                    get_logger(), *get_clock(), 2000,
                    "GM6020 ID 2 CAN1 feedback 0x206: yaw encoder raw=%d",
                    yaw_motor.last_raw_angle());
            else
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000, "GM6020 ID 2 CAN1 feedback: no recent 0x206");
        }
        if (motor_m2006_) {
            motor_m2006_->update(space);
            const auto& motor = motor_m2006_->motor();
            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 2000, "M2006 ID %u CAN1 feedback 0x%03X: %s",
                static_cast<unsigned>(motor.id()), static_cast<unsigned>(motor.recv_id()),
                motor.alive() ? "received" : "no recent feedback");
        }
        if (chassis_)
            chassis_->update(chassis_motion, chassis_yaw(yaw_motor));
    }

private:
    enum class BoardMode { kBoth, kBoard1, kBoard2 };

    struct YawFollow {
        std::optional<int> zero_encoder_count;
        double direction;
    };

    static std::optional<YawFollow> read_yaw_follow(rclcpp::Node& node) {
        if (!node.get_parameter_or("chassis.yaw_follow.enabled", false))
            return std::nullopt;

        const auto zero =
            node.get_parameter_or("chassis.yaw_follow.zero_encoder_count", std::int64_t{-1});
        if (zero < -1 || zero >= 8192)
            throw std::invalid_argument(
                "chassis.yaw_follow.zero_encoder_count must be -1 or between 0 and 8191");
        const auto direction =
            node.get_parameter_or("chassis.yaw_follow.direction", std::int64_t{1});
        if (direction != -1 && direction != 1)
            throw std::invalid_argument("chassis.yaw_follow.direction must be -1 or 1");

        return YawFollow{
            zero == -1 ? std::nullopt : std::optional{static_cast<int>(zero)},
            static_cast<double>(direction)};
    }

    std::optional<double> chassis_yaw(const device::DjiMotor& yaw_motor) const {
        if (!yaw_follow_)
            return 0.0;
        if (!yaw_follow_->zero_encoder_count || !yaw_motor.alive())
            return std::nullopt;
        return yaw_follow_->direction * yaw_motor.angle();
    }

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
            const std::string& parameter_prefix, std::uint8_t id, int zero_encoder_count = 0)
            : MotorControl{
                  hardware,
                  command,
                  interface_prefix,
                  parameter_prefix,
                  device::DjiMotor::Config{device::DjiMotor::Type::kGM6020Voltage, id}
                      .enable_multi_turn_angle()
                      .set_encoder_zero_point(zero_encoder_count),
                  read_number_parameter(hardware, parameter_prefix + "target_speed_rpm", 100.0)} {
            enable_angle_hold(hardware, parameter_prefix);
        }

        MotorControl(
            MiniInfantry1& hardware, Command& command, const std::string& interface_prefix,
            const std::string& parameter_prefix, const device::DjiMotor::Config& config,
            double target_output_speed_rpm)
            : jog_velocity_{target_output_speed_rpm * (2.0 * std::numbers::pi / 60.0)}
            , speed_pid_{controller::pid::make_pid_calculator(
                  hardware, parameter_prefix + "speed_pid.", 0.08, 0.0006, 0.0)}
            , motor_{hardware, command, interface_prefix, config} {
            if (!std::isfinite(jog_velocity_) || jog_velocity_ <= 0.0)
                throw std::invalid_argument(
                    parameter_prefix + "target speed must be finite and positive");
            if (!(speed_pid_.output_min <= speed_pid_.output_max))
                throw std::invalid_argument(
                    parameter_prefix + "speed_pid.output_min must be <= output_max");
            if (!(speed_pid_.integral_min <= speed_pid_.integral_max))
                throw std::invalid_argument(
                    parameter_prefix + "speed_pid.integral_min must be <= integral_max");
            hardware.register_output(interface_prefix + "/control_torque", control_torque_, 0.0);
        }

        void enable_angle_hold(rclcpp::Node& node, const std::string& parameter_prefix) {
            angle_pid_.emplace(
                controller::pid::make_pid_calculator(
                    node, parameter_prefix + "angle_pid.", 6.0, 0.0, 0.0));
            if (!(angle_pid_->integral_min <= angle_pid_->integral_max))
                throw std::invalid_argument(
                    parameter_prefix + "angle_pid.integral_min must be <= integral_max");
            angle_pid_->output_min = -jog_velocity_;
            angle_pid_->output_max = jog_velocity_;
        }

        void set_torque_limit(rclcpp::Node& node, const std::string& name, double default_value) {
            const double torque_limit = read_number_parameter(node, name, default_value);
            if (!(torque_limit >= 0.0 && torque_limit <= motor_.max_torque()))
                throw std::invalid_argument(
                    name + " must be between 0 and the driver torque limit ("
                    + std::to_string(motor_.max_torque()) + " N*m)");
            speed_pid_.output_min = -torque_limit;
            speed_pid_.output_max = torque_limit;
        }

        void update(std::optional<int> direction) {
            motor_.update_status();
            if (!motor_.alive())
                direction.reset();
            update_control(direction, direction == 0);
        }

        void update_control(std::optional<double> speed_ratio, bool hold_position) {
            const auto direction = speed_ratio.transform([](double ratio) {
                constexpr double kZeroTolerance = 1e-12;
                return static_cast<int>(ratio > kZeroTolerance)
                     - static_cast<int>(ratio < -kZeroTolerance);
            });
            if (direction != last_direction_ || hold_position != holding_position_) {
                if (angle_pid_) {
                    angle_pid_->reset();
                    hold_angle_ = motor_.angle();
                }
                speed_pid_.reset();
                last_direction_ = direction;
                holding_position_ = hold_position;
            }

            if (!speed_ratio || (hold_position && !angle_pid_)) {
                *control_torque_ = 0.0;
                return;
            }

            const double target_velocity = hold_position
                                             ? angle_pid_->update(hold_angle_ - motor_.angle())
                                             : *speed_ratio * jog_velocity_;
            *control_torque_ = speed_pid_.update(target_velocity - motor_.velocity());
        }

        device::DjiMotor& motor() { return motor_; }

    private:
        const double jog_velocity_;
        std::optional<controller::pid::PidCalculator> angle_pid_;
        controller::pid::PidCalculator speed_pid_;
        std::optional<int> last_direction_;
        bool holding_position_ = false;
        double hold_angle_ = 0.0;
        OutputInterface<double> control_torque_;
        device::DjiMotor motor_;
    };

    class Chassis {
    public:
        Chassis(MiniInfantry1& hardware, Command& command)
            : motion_directions_{read_motion_directions(hardware)} {
            const auto motor_defaults =
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508}.enable_multi_turn_angle();
            // Older YAML files specify rotor RPM. The output-shaft setting takes precedence.
            const double output_rpm =
                hardware.has_parameter("chassis.target_output_speed_rpm")
                    ? read_number_parameter(hardware, "chassis.target_output_speed_rpm", 0.0)
                    : read_number_parameter(hardware, "chassis.target_speed_rpm", 1000.0)
                          / motor_defaults.reduction_ratio;

            constexpr std::array wheel_names{
                "/chassis/right_front_wheel", "/chassis/left_front_wheel",
                "/chassis/left_back_wheel", "/chassis/right_back_wheel"};
            const auto& forward = motion_directions_[std::to_underlying(ChassisMotion::kForward)];
            for (std::size_t index = 0; index < wheels_.size(); ++index) {
                auto config = motor_defaults;
                config.id = static_cast<std::uint8_t>(index + 1);
                if (forward[index] < 0)
                    config.set_reversed();

                auto& wheel = wheels_[index].emplace(
                    hardware, command, wheel_names[index], "chassis.", config, output_rpm);
                wheel.enable_angle_hold(hardware, "chassis.");
            }
        }

        void update(std::optional<ChassisMotion> motion, std::optional<double> yaw) {
            // A partial set of wheel commands cannot produce the requested chassis motion.
            for (auto& wheel : wheels_) {
                wheel->motor().update_status();
                if (!wheel->motor().alive())
                    motion.reset();
            }
            const bool driving = motion && *motion != ChassisMotion::kHold && yaw;
            const auto speed_ratios =
                driving ? wheel_speed_ratios(*motion, *yaw) : WheelSpeedRatios{};
            for (std::size_t index = 0; index < wheels_.size(); ++index) {
                wheels_[index]->update_control(
                    motion ? std::optional{speed_ratios[index]} : std::nullopt, motion && !driving);
            }
        }

        device::CanPacket8 command_packet() {
            auto packet = device::CanPacket8{0};
            for (auto& wheel : wheels_)
                packet << wheel->motor();
            return packet;
        }

        void store_status(std::uint32_t can_id, std::span<const std::byte> data) {
            for (auto& wheel : wheels_)
                if (wheel->motor().match_then_store_status(can_id, data))
                    return;
        }

    private:
        using WheelDirections = std::array<int, 4>;
        using MotionDirections = std::array<WheelDirections, 5>;
        using WheelSpeedRatios = std::array<double, 4>;

        WheelSpeedRatios wheel_speed_ratios(ChassisMotion motion, double yaw) const {
            constexpr std::array<std::array<double, 2>, 5> key_velocities{
                {{0.0, 0.0}, {1.0, 0.0}, {-1.0, 0.0}, {0.0, 1.0}, {0.0, -1.0}}};
            const auto& [x, y] = key_velocities[std::to_underlying(motion)];
            // As in ChassisController, +x points forward and +y points left.
            const Eigen::Vector2d body_velocity = Eigen::Rotation2Dd{yaw} * Eigen::Vector2d{x, y};
            const auto& longitudinal = motion_directions_[std::to_underlying(
                body_velocity.x() >= 0.0 ? ChassisMotion::kForward : ChassisMotion::kBackward)];
            const auto& lateral = motion_directions_[std::to_underlying(
                body_velocity.y() >= 0.0 ? ChassisMotion::kLeft : ChassisMotion::kRight)];
            const auto& forward = motion_directions_[std::to_underlying(ChassisMotion::kForward)];

            WheelSpeedRatios ratios{};
            double peak = 1.0;
            for (std::size_t index = 0; index < ratios.size(); ++index) {
                // Project translation onto each 45-degree wheel using its configured mounting sign.
                ratios[index] = (std::abs(body_velocity.x()) * longitudinal[index]
                                 + std::abs(body_velocity.y()) * lateral[index])
                              * forward[index];
                peak = std::max(peak, std::abs(ratios[index]));
            }
            for (auto& ratio : ratios)
                ratio /= peak;
            return ratios;
        }

        static WheelDirections read_wheel_directions(
            rclcpp::Node& node, const std::string& name, WheelDirections defaults) {
            if (!node.has_parameter(name))
                return defaults;

            const auto directions = node.get_parameter(name).as_integer_array();
            if (directions.size() != defaults.size())
                throw std::invalid_argument(name + " must contain four values");

            WheelDirections result{};
            for (std::size_t index = 0; index < result.size(); ++index) {
                if (directions[index] != -1 && directions[index] != 1)
                    throw std::invalid_argument(name + " must contain only -1 or 1");
                result[index] = static_cast<int>(directions[index]);
            }
            return result;
        }

        static WheelDirections reverse_directions(WheelDirections directions) {
            for (auto& direction : directions)
                direction = -direction;
            return directions;
        }

        static MotionDirections read_motion_directions(rclcpp::Node& node) {
            const auto forward = read_wheel_directions(
                node,
                node.has_parameter("chassis.motion_directions.forward")
                    ? "chassis.motion_directions.forward"
                    : "chassis.wheel_directions",
                {-1, 1, 1, -1});
            const auto left =
                read_wheel_directions(node, "chassis.motion_directions.left", {1, 1, -1, -1});

            MotionDirections directions{};
            directions[std::to_underlying(ChassisMotion::kForward)] = forward;
            directions[std::to_underlying(ChassisMotion::kBackward)] = read_wheel_directions(
                node, "chassis.motion_directions.backward", reverse_directions(forward));
            directions[std::to_underlying(ChassisMotion::kLeft)] = left;
            directions[std::to_underlying(ChassisMotion::kRight)] = read_wheel_directions(
                node, "chassis.motion_directions.right", reverse_directions(left));
            return directions;
        }

        const MotionDirections motion_directions_;
        std::array<std::optional<MotorControl>, 4> wheels_;
    };

    class CanBoard final : public librmcs::board::CBoard::Callback {
    public:
        CanBoard(
            std::string_view serial, device::DjiMotor& motor,
            device::DjiMotor* shared_motor = nullptr, Chassis* chassis = nullptr)
            : motor_{motor}
            , shared_motor_{shared_motor}
            , chassis_{chassis}
            , board_{*this, serial} {}

        void command_update() {
            // Unassigned slots in the 0x1FF frame remain zero.
            auto packet = device::CanPacket8{0};
            packet << motor_;
            if (shared_motor_)
                packet << *shared_motor_;
            auto transmission = board_.start_transmit();
            transmission.can_transmit(
                Spec::kCans.kCan1, {.can_id = motor_.send_id(), .can_data = packet.as_bytes()});
            if (chassis_) {
                auto chassis_packet = chassis_->command_packet();
                transmission.can_transmit(
                    Spec::kCans.kCan1, {.can_id = 0x200, .can_data = chassis_packet.as_bytes()});
            }
        }

    private:
        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (can != Spec::kCans.kCan1 || data.is_extended_can_id || data.is_remote_transmission)
                return;
            if (motor_.match_then_store_status(data.can_id, data.can_data))
                return;
            if (shared_motor_ && shared_motor_->match_then_store_status(data.can_id, data.can_data))
                return;
            if (chassis_)
                chassis_->store_status(data.can_id, data.can_data);
        }

        device::DjiMotor& motor_;
        device::DjiMotor* shared_motor_;
        Chassis* chassis_;
        librmcs::board::CBoard board_;
    };

    void command_update() {
        if (board_1_)
            board_1_->command_update();
        if (board_2_)
            board_2_->command_update();
    }

    const BoardMode board_mode_;
    const std::optional<YawFollow> yaw_follow_;
    Keyboard keyboard_;
    std::shared_ptr<Command> command_;
    MotorControl motor_1_;
    MotorControl motor_2_;
    std::optional<MotorControl> motor_m2006_;
    std::optional<Chassis> chassis_;
    std::unique_ptr<CanBoard> board_1_;
    std::unique_ptr<CanBoard> board_2_;
};

} // namespace rmcs_core::hardware

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::MiniInfantry1, rmcs_executor::Component)
