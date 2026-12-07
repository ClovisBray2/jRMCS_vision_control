#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include <eigen3/Eigen/Geometry>
#include <librmcs/board/c_board.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rmcs_executor/component.hpp>

#include "controller/pid/pid_calculator.hpp"
#include "filter/low_pass_filter.hpp"
#include "hardware/camera_tag_follow.hpp"
#include "hardware/device/bmi088_ekf.hpp"
#include "hardware/device/board_clock_lifter.hpp"
#include "hardware/device/can_packet.hpp"
#include "hardware/device/dji_motor.hpp"
#include "hardware/device/dr16.hpp"
#include "hardware/tag_distance_gate.hpp"

namespace rmcs_core::hardware {

namespace {

double read_number_parameter(rclcpp::Node& node, const std::string& name, double default_value) {
    if (!node.has_parameter(name))
        node.declare_parameter<double>(name, default_value);
    const auto value = node.get_parameter(name);
    return value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER
             ? static_cast<double>(value.as_int())
             : value.as_double();
}

struct ManualCommands {
    std::optional<double> pitch, yaw;
    bool run_m2006 = false;
    std::optional<Eigen::Vector2d> chassis_motion;
    rmcs_msgs::Switch s2 = rmcs_msgs::Switch::UNKNOWN;
    rmcs_msgs::Switch s1 = rmcs_msgs::Switch::UNKNOWN;
};

const char* switch_name(rmcs_msgs::Switch position) {
    switch (position) {
    case rmcs_msgs::Switch::UP: return "UP";
    case rmcs_msgs::Switch::MIDDLE: return "MIDDLE";
    case rmcs_msgs::Switch::DOWN: return "DOWN";
    default: return "UNKNOWN";
    }
}

ManualCommands manual_commands(const device::Dr16& remote) {
    ManualCommands commands;
    commands.s2 = remote.switch_left();
    commands.s1 = remote.switch_right();
    if (!rmcs_msgs::remote_control_enabled(commands.s2, commands.s1))
        return commands;

    const auto left = remote.joystick_left();
    commands.pitch = -left.x();
    commands.yaw = left.y();
    commands.run_m2006 = commands.s2 == rmcs_msgs::Switch::DOWN;
    commands.chassis_motion = remote.joystick_right();
    return commands;
}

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
        , command_{create_partner_component<Command>(get_component_name() + "_command", *this)}
        , motor_1_{*this, *command_, "/gm6020", "", 1}
        , motor_2_{*this,       *command_,
                   "/gm6020_2", "motor_2.",
                   2,           yaw_follow_ ? yaw_follow_->zero_encoder_count.value_or(0) : 0} {
        motor_1_.enable_angle_hold(*this, "");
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
            const auto distance_topic = get_parameter_or("m2006.distance_status_topic", std::string{});
            if (!distance_topic.empty())
                m2006_distance_gate_.emplace(*this, distance_topic);
        }

        const auto tag_topic = get_parameter_or("camera_tag_follow.markers_topic", std::string{});
        if (!tag_topic.empty())
            camera_tag_follow_.emplace(*this, tag_topic);

        if (board_mode_ != BoardMode::kBoard1 && get_parameter_or("chassis.enabled", false)) {
            if (serial_2.empty())
                throw std::invalid_argument("chassis.enabled requires motor_2.board_serial");
            chassis_.emplace(*this, *command_, yaw_follow_ && yaw_follow_->rotate_chassis);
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
                chassis_ ? &*chassis_ : nullptr, chassis_rotation_enabled());
    }

    void update() override {
        auto input = (board_2_ ? board_2_ : board_1_)->read_commands();
        const auto tracking = camera_tag_follow_ && input.yaw ? camera_tag_follow_->command()
                                                              : std::nullopt;
        if (tracking) {
            input.pitch = tracking->pitch;
            input.yaw = tracking->yaw;
        }
        const auto& yaw_motor = motor_2_.motor();
        std::optional<double> body_yaw_rate;
        if (chassis_rotation_enabled()) {
            body_yaw_rate = board_2_->yaw_rate();
            if (!body_yaw_rate)
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000,
                    "Chassis yaw rotation is waiting for the second C board IMU");
        }
        if (board_mode_ != BoardMode::kBoard2) {
            motor_1_.update(input.pitch);
            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 2000, "GM6020 ID 1 CAN1 feedback: %s",
                motor_1_.motor().alive() ? "0x205 received" : "no recent 0x205");
        }
        std::optional<double> relative_yaw;
        if (board_mode_ != BoardMode::kBoard1) {
            const auto chassis_rate_in_motor_axis = body_yaw_rate.transform(
                [this](double rate) { return yaw_follow_->direction * rate; });
            motor_2_.update(
                input.yaw, MotorControl::IdleControl::kZeroSpeed, chassis_rate_in_motor_axis);
            relative_yaw = gimbal_yaw_in_chassis(yaw_motor);
            if (yaw_motor.alive()) {
                constexpr double kRadToDeg = 180.0 / std::numbers::pi;
                constexpr double kUnavailable = std::numeric_limits<double>::quiet_NaN();
                const auto gimbal_world_rate = body_yaw_rate.transform([&](double rate) {
                    return rate + yaw_follow_->direction * yaw_motor.velocity();
                });
                RCLCPP_INFO_THROTTLE(
                    get_logger(), *get_clock(), 2000,
                    "GM6020 ID 2 CAN1 feedback 0x206: yaw encoder raw=%d, "
                    "relative yaw=%+.1f deg, chassis yaw rate=%+.1f deg/s, "
                    "gimbal world yaw rate=%+.1f deg/s",
                    yaw_motor.last_raw_angle(),
                    yaw_follow_ ? relative_yaw.value_or(kUnavailable) * kRadToDeg : kUnavailable,
                    body_yaw_rate.value_or(kUnavailable) * kRadToDeg,
                    gimbal_world_rate.value_or(kUnavailable) * kRadToDeg);
            } else {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000, "GM6020 ID 2 CAN1 feedback: no recent 0x206");
            }
        }
        if (motor_m2006_) {
            const bool distance_ok = !m2006_distance_gate_ || m2006_distance_gate_->in_range();
            motor_m2006_->update(
                input.run_m2006 && distance_ok ? std::optional{1.0} : std::nullopt);
            const auto& motor = motor_m2006_->motor();
            const char* vision = m2006_distance_gate_ ? (distance_ok ? "IN_RANGE" : "NOT_READY")
                                                    : "MANUAL";
            constexpr double kRadPerSecToRpm = 60.0 / (2.0 * std::numbers::pi);
            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "M2006 ID %u CAN1 feedback 0x%03X: %s | S2=%s S1=%s vision=%s "
                "command=%+.3f Nm measured=%+.3f Nm speed=%+.1f rpm",
                static_cast<unsigned>(motor.id()), static_cast<unsigned>(motor.recv_id()),
                motor.alive() ? "received" : "no recent feedback", switch_name(input.s2),
                switch_name(input.s1), vision, motor.control_torque(), motor.torque(),
                motor.velocity() * kRadPerSecToRpm);
        }
        if (chassis_)
            chassis_->update(input.chassis_motion, relative_yaw, body_yaw_rate);
    }

private:
    enum class BoardMode { kBoth, kBoard1, kBoard2 };

    struct YawFollow {
        std::optional<int> zero_encoder_count;
        double direction;
        bool rotate_chassis;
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
            static_cast<double>(direction),
            node.get_parameter_or("chassis.yaw_follow.rotate_chassis", false)};
    }

    bool chassis_rotation_enabled() const {
        return chassis_ && yaw_follow_ && yaw_follow_->rotate_chassis
            && yaw_follow_->zero_encoder_count;
    }

    std::optional<double> gimbal_yaw_in_chassis(const device::DjiMotor& yaw_motor) const {
        if (!yaw_follow_)
            return 0.0;
        if (!yaw_follow_->zero_encoder_count || !yaw_motor.alive())
            return std::nullopt;
        return std::remainder(yaw_follow_->direction * yaw_motor.angle(), 2.0 * std::numbers::pi);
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
        enum class IdleControl { kHoldAngle, kZeroSpeed };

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
                  read_number_parameter(hardware, parameter_prefix + "target_speed_rpm", 100.0)} {}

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

        void update(
            std::optional<double> direction, IdleControl idle_control = IdleControl::kHoldAngle,
            std::optional<double> velocity_compensation = std::nullopt) {
            motor_.update_status();
            if (!motor_.alive())
                direction.reset();

            constexpr double kStationaryChassisRate = 0.02; // rad/s
            const bool braking_only =
                direction == 0 && idle_control == IdleControl::kZeroSpeed
                && std::abs(velocity_compensation.value_or(0.0)) < kStationaryChassisRate;
            if (braking_only && motor_.velocity() == 0.0)
                direction.reset();
            update_control(
                direction, direction == 0 && idle_control == IdleControl::kHoldAngle,
                velocity_compensation, braking_only);
        }

        void update_control(
            std::optional<double> speed_ratio, bool hold_position,
            std::optional<double> velocity_compensation = std::nullopt, bool braking_only = false) {
            const auto direction = speed_ratio.transform([](double ratio) {
                constexpr double kZeroTolerance = 1e-12;
                return static_cast<int>(ratio > kZeroTolerance)
                     - static_cast<int>(ratio < -kZeroTolerance);
            });
            if (direction != last_direction_ || hold_position != holding_position_
                || velocity_compensation.has_value() != velocity_compensated_) {
                if (angle_pid_) {
                    angle_pid_->reset();
                    if (hold_position)
                        hold_angle_ = motor_.angle();
                }
                speed_pid_.reset();
                last_direction_ = direction;
                holding_position_ = hold_position;
                velocity_compensated_ = velocity_compensation.has_value();
            }

            if (!speed_ratio || (hold_position && !angle_pid_)) {
                *control_torque_ = 0.0;
                return;
            }

            const double target_velocity = hold_position
                                             ? angle_pid_->update(hold_angle_ - motor_.angle())
                                             : *speed_ratio * jog_velocity_;
            // As in EccentricDualYaw, add the chassis rate to get the gimbal's world rate.
            const double velocity = motor_.velocity() + velocity_compensation.value_or(0.0);
            if (braking_only)
                speed_pid_.clear_integral();
            const double torque = speed_pid_.update(target_velocity - velocity);
            // With the chassis stopped, use the speed loop only to dissipate residual motion.
            *control_torque_ = braking_only && !(torque * velocity < 0.0) ? 0.0 : torque;
        }

        device::DjiMotor& motor() { return motor_; }

    private:
        const double jog_velocity_;
        std::optional<controller::pid::PidCalculator> angle_pid_;
        controller::pid::PidCalculator speed_pid_;
        std::optional<int> last_direction_;
        bool holding_position_ = false;
        bool velocity_compensated_ = false;
        double hold_angle_ = 0.0;
        OutputInterface<double> control_torque_;
        device::DjiMotor motor_;
    };

    class Chassis {
    public:
        Chassis(MiniInfantry1& hardware, Command& command, bool rotate_with_yaw)
            : motion_directions_{read_motion_directions(hardware)} {
            if (rotate_with_yaw) {
                const double deadband_deg = read_number_parameter(
                    hardware, "chassis.yaw_follow.rotation_deadband_deg", 3.0);
                if (!std::isfinite(deadband_deg) || deadband_deg < 0.0 || deadband_deg >= 180.0)
                    throw std::invalid_argument(
                        "chassis.yaw_follow.rotation_deadband_deg must be in [0, 180)");
                rotation_deadband_ = deadband_deg * (std::numbers::pi / 180.0);

                const double restart_deg = read_number_parameter(
                    hardware, "chassis.yaw_follow.rotation_restart_deg",
                    std::min(180.0, deadband_deg + 3.0));
                if (!(restart_deg >= deadband_deg && restart_deg <= 180.0))
                    throw std::invalid_argument(
                        "chassis.yaw_follow.rotation_restart_deg must be between the deadband and "
                        "180");
                rotation_restart_ = restart_deg * (std::numbers::pi / 180.0);

                rotation_rate_damping_ = read_number_parameter(
                    hardware, "chassis.yaw_follow.rotation_rate_damping", 0.25);
                if (!std::isfinite(rotation_rate_damping_) || rotation_rate_damping_ < 0.0)
                    throw std::invalid_argument(
                        "chassis.yaw_follow.rotation_rate_damping must be finite and nonnegative");

                const double max_ratio = read_number_parameter(
                    hardware, "chassis.yaw_follow.max_rotation_speed_ratio", 1.0);
                if (!(max_ratio > 0.0 && max_ratio <= 1.0))
                    throw std::invalid_argument(
                        "chassis.yaw_follow.max_rotation_speed_ratio must be in (0, 1]");
                rotation_pid_.emplace(
                    controller::pid::make_pid_calculator(
                        hardware, "chassis.yaw_follow.rotation_pid.", 1.0, 0.0, 0.0));
                if (!(rotation_pid_->integral_min <= rotation_pid_->integral_max))
                    throw std::invalid_argument(
                        "chassis.yaw_follow.rotation_pid.integral_min must be <= integral_max");
                rotation_pid_->output_min = -max_ratio;
                rotation_pid_->output_max = max_ratio;
            }

            const auto motor_defaults =
                device::DjiMotor::Config{device::DjiMotor::Type::kM3508}.enable_multi_turn_angle();
            // Older YAML files specify rotor RPM. The output-shaft setting takes precedence.
            const double output_rpm =
                hardware.has_parameter("chassis.target_output_speed_rpm")
                    ? read_number_parameter(hardware, "chassis.target_output_speed_rpm", 0.0)
                    : read_number_parameter(hardware, "chassis.target_speed_rpm", 1000.0)
                          / motor_defaults.reduction_ratio;
            const bool has_torque_limit = hardware.has_parameter("chassis.torque_limit_nm");

            constexpr std::array wheel_names{
                "/chassis/right_front_wheel", "/chassis/left_front_wheel",
                "/chassis/left_back_wheel", "/chassis/right_back_wheel"};
            const auto& forward = motion_directions_[std::to_underlying(Direction::kForward)];
            for (std::size_t index = 0; index < wheels_.size(); ++index) {
                auto config = motor_defaults;
                config.id = static_cast<std::uint8_t>(index + 1);
                if (forward[index] < 0)
                    config.set_reversed();

                auto& wheel = wheels_[index].emplace(
                    hardware, command, wheel_names[index], "chassis.", config, output_rpm);
                wheel.enable_angle_hold(hardware, "chassis.");
                if (has_torque_limit)
                    wheel.set_torque_limit(
                        hardware, "chassis.torque_limit_nm", wheel.motor().max_torque());
            }
        }

        void update(
            std::optional<Eigen::Vector2d> motion, std::optional<double> relative_yaw,
            std::optional<double> body_yaw_rate) {
            // A partial set of wheel commands cannot produce the requested chassis motion.
            for (auto& wheel : wheels_) {
                wheel->motor().update_status();
                if (!wheel->motor().alive())
                    motion.reset();
            }
            // Follow the measured encoder angle so physical alignment ends the turn.
            const auto rotation_ratio =
                calculate_rotation_ratio(motion ? relative_yaw : std::nullopt, body_yaw_rate);
            const bool driving = motion && relative_yaw && (!motion->isZero() || rotation_ratio);
            const auto speed_ratios =
                driving ? wheel_speed_ratios(*motion, *relative_yaw, rotation_ratio.value_or(0.0))
                        : WheelSpeedRatios{};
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
        enum class Direction : std::size_t { kForward, kBackward, kLeft, kRight };

        using WheelDirections = std::array<int, 4>;
        using MotionDirections = std::array<WheelDirections, 4>;
        using WheelSpeedRatios = std::array<double, 4>;

        std::optional<double> calculate_rotation_ratio(
            std::optional<double> relative_yaw, std::optional<double> body_yaw_rate) {
            if (!rotation_pid_)
                return std::nullopt;

            if (!relative_yaw || !body_yaw_rate) {
                rotation_active_ = false;
                rotation_pid_->reset();
                return std::nullopt;
            }

            const double error = *relative_yaw;
            const double magnitude = std::abs(error);
            if (magnitude <= rotation_deadband_) {
                rotation_active_ = false;
                rotation_pid_->reset();
                return std::nullopt;
            }
            if (!rotation_active_ && magnitude < rotation_restart_)
                return std::nullopt;

            rotation_active_ = true;
            const double damped_ratio =
                rotation_pid_->update(error) - rotation_rate_damping_ * *body_yaw_rate;
            // The wheel speed loop can brake at a zero target without requesting a reverse turn.
            return error > 0.0 ? std::clamp(damped_ratio, 0.0, rotation_pid_->output_max)
                               : std::clamp(damped_ratio, rotation_pid_->output_min, 0.0);
        }

        WheelSpeedRatios
            wheel_speed_ratios(const Eigen::Vector2d& motion, double yaw, double rotation) const {
            const Eigen::Vector2d body_velocity =
                Eigen::Rotation2Dd{yaw} * (motion / std::max(1.0, motion.norm()));
            const auto& longitudinal = motion_directions_[std::to_underlying(
                body_velocity.x() >= 0.0 ? Direction::kForward : Direction::kBackward)];
            const auto& lateral = motion_directions_[std::to_underlying(
                body_velocity.y() >= 0.0 ? Direction::kLeft : Direction::kRight)];
            const auto& forward = motion_directions_[std::to_underlying(Direction::kForward)];
            const auto& left = motion_directions_[std::to_underlying(Direction::kLeft)];
            constexpr std::array front_side{1, 1, -1, -1};
            constexpr std::array left_side{-1, 1, 1, -1};

            WheelSpeedRatios ratios{};
            double peak = 1.0;
            for (std::size_t index = 0; index < ratios.size(); ++index) {
                // Project both translation and the wheel's tangential rotation velocity.
                const double turn =
                    0.5 * rotation
                    * (front_side[index] * left[index] - left_side[index] * forward[index]);
                ratios[index] = (std::abs(body_velocity.x()) * longitudinal[index]
                                 + std::abs(body_velocity.y()) * lateral[index] + turn)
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
            directions[std::to_underlying(Direction::kForward)] = forward;
            directions[std::to_underlying(Direction::kBackward)] = read_wheel_directions(
                node, "chassis.motion_directions.backward", reverse_directions(forward));
            directions[std::to_underlying(Direction::kLeft)] = left;
            directions[std::to_underlying(Direction::kRight)] = read_wheel_directions(
                node, "chassis.motion_directions.right", reverse_directions(left));
            return directions;
        }

        const MotionDirections motion_directions_;
        std::optional<controller::pid::PidCalculator> rotation_pid_;
        double rotation_deadband_ = 0.0;
        double rotation_restart_ = 0.0;
        double rotation_rate_damping_ = 0.0;
        bool rotation_active_ = false;
        std::array<std::optional<MotorControl>, 4> wheels_;
    };

    class CanBoard final : public librmcs::board::CBoard::Callback {
    public:
        CanBoard(
            std::string_view serial, device::DjiMotor& motor,
            device::DjiMotor* shared_motor = nullptr, Chassis* chassis = nullptr,
            bool track_chassis_yaw = false)
            : motor_{motor}
            , shared_motor_{shared_motor}
            , chassis_{chassis}
            , imu_{track_chassis_yaw ? std::make_unique<device::Bmi088Ekf>() : nullptr}
            , board_{*this, serial} {}

        ManualCommands read_commands() {
            const std::lock_guard lock{remote_mutex_};
            remote_.update_status();
            return manual_commands(remote_);
        }

        std::optional<double> yaw_rate() {
            if (!imu_)
                return std::nullopt;
            const auto snapshot = imu_->snapshot();
            if (!snapshot)
                return std::nullopt;

            const auto now = std::chrono::steady_clock::now();
            if (snapshot->timestamp != last_imu_timestamp_) {
                const auto previous = std::exchange(last_imu_timestamp_, snapshot->timestamp);
                if (previous) {
                    const auto elapsed = snapshot->timestamp - *previous;
                    // Project the bias-corrected gyro onto vertical, regardless of board mounting.
                    const double velocity = (snapshot->orientation * snapshot->gyro_body).z();
                    if (elapsed.count() > 0 && elapsed <= kImuTimeout && std::isfinite(velocity)) {
                        if (!last_imu_update_ || now - *last_imu_update_ > kImuTimeout)
                            yaw_rate_filter_.reset();
                        const double sample_period = std::chrono::duration<double>{elapsed}.count();
                        yaw_rate_filter_.set_cutoff(kYawRateCutoffHz, 1.0 / sample_period);
                        yaw_rate_ = yaw_rate_filter_.update(velocity);
                        last_imu_update_ = now;
                    } else {
                        last_imu_update_.reset();
                    }
                }
            }
            if (!last_imu_update_ || now - *last_imu_update_ > kImuTimeout)
                return std::nullopt;
            return yaw_rate_;
        }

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
        static constexpr auto kImuTimeout = std::chrono::milliseconds{50};
        static constexpr double kYawRateCutoffHz = 60.0;

        void uart_receive_callback(const Spec::Uart& uart, const View::Uart& data) override {
            if (uart == Spec::kUarts.kDbus) {
                const std::lock_guard lock{remote_mutex_};
                remote_.store_status(data.uart_data.data(), data.uart_data.size());
            }
        }

        void accelerometer_receive_callback(const View::ImuAccelerometer& data) override {
            if (!imu_)
                return;
            const auto timestamp = board_clock_lifter_.advance_timebase(data.timestamp_quarter_us);
            imu_->push_accelerometer_sample(data.x, data.y, data.z, timestamp);
        }

        void gyroscope_receive_callback(const View::ImuGyroscope& data) override {
            if (!imu_)
                return;
            const auto timestamp = board_clock_lifter_.lift_timestamp(data.timestamp_quarter_us);
            if (timestamp)
                imu_->try_update_with_gyroscope_sample(data.x, data.y, data.z, *timestamp);
        }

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
        std::unique_ptr<device::Bmi088Ekf> imu_;
        device::BoardClockLifter board_clock_lifter_;
        std::optional<device::Bmi088Ekf::TimePoint> last_imu_timestamp_;
        std::optional<std::chrono::steady_clock::time_point> last_imu_update_;
        filter::LowPassFilter<> yaw_rate_filter_{kYawRateCutoffHz, 1000.0};
        double yaw_rate_ = 0.0;
        std::mutex remote_mutex_;
        device::Dr16 remote_;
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
    std::shared_ptr<Command> command_;
    MotorControl motor_1_;
    MotorControl motor_2_;
    std::optional<MotorControl> motor_m2006_;
    std::optional<TagDistanceGate> m2006_distance_gate_;
    std::optional<CameraTagFollow> camera_tag_follow_;
    std::optional<Chassis> chassis_;
    std::unique_ptr<CanBoard> board_1_;
    std::unique_ptr<CanBoard> board_2_;
};

} // namespace rmcs_core::hardware

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::MiniInfantry1, rmcs_executor::Component)
