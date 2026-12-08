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
#include <vector>

#include <eigen3/Eigen/Geometry>
#include <librmcs/board/c_board.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>

#include "controller/pid/pid_calculator.hpp"
#include "filter/low_pass_filter.hpp"
#include "hardware/device/bmi088_ekf.hpp"
#include "hardware/device/board_clock_lifter.hpp"
#include "hardware/device/can_packet.hpp"
#include "hardware/device/dji_motor.hpp"
#include "hardware/device/dr16.hpp"
#include "hardware/mini_infantry_gimbal_imu.hpp"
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
    Eigen::Vector2d gimbal_motion = Eigen::Vector2d::Zero();
    Eigen::Vector2d mouse_velocity = Eigen::Vector2d::Zero();
    rmcs_msgs::Mouse mouse = rmcs_msgs::Mouse::zero();
    bool run_m2006 = false;
    Eigen::Vector2d chassis_motion = Eigen::Vector2d::Zero();
    rmcs_msgs::Keyboard keyboard = rmcs_msgs::Keyboard::zero();
    double rotary_knob = 0.0;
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

    commands.gimbal_motion = remote.joystick_left();
    commands.mouse_velocity = remote.mouse_velocity();
    commands.mouse = remote.mouse();
    commands.run_m2006 = commands.s2 == rmcs_msgs::Switch::DOWN;
    commands.chassis_motion = remote.joystick_right();
    commands.keyboard = remote.keyboard();
    commands.rotary_knob = remote.rotary_knob();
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
        , chassis_enabled_{board_mode_ != BoardMode::kBoard1 && get_parameter_or("chassis.enabled", false)}
        , yaw_follow_{read_yaw_follow(*this)}
        , command_{create_partner_component<Command>(get_component_name() + "_command", *this)}
        , pitch_zero_{read_pitch_zero(*this)}
        , pitch_motor_{*this, *command_, "/gimbal/pitch", pitch_motor_config(*this, pitch_zero_)}
        , yaw_motor_{
              *this, *command_, "/gimbal/yaw", yaw_motor_config(yaw_follow_)}
        , chassis_{
              *this, *command_, chassis_enabled_ && yaw_follow_ && yaw_follow_->rotate_chassis}
        , gimbal_imu_{
              static_cast<std::int16_t>(get_parameter_or("imu_bias_x", std::int64_t{0})),
              static_cast<std::int16_t>(get_parameter_or("imu_bias_y", std::int64_t{0})),
              static_cast<std::int16_t>(get_parameter_or("imu_bias_z", std::int64_t{0}))} {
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

        register_output("/tf", tf_);
        tf_->set_transform<rmcs_description::PitchLink, rmcs_description::CameraLink>(
            Eigen::Isometry3d::Identity());
        register_output("/gimbal/pitch/available", pitch_available_, false);
        register_output("/gimbal/yaw/available", yaw_available_, false);
        register_output("/gimbal/pitch/velocity_imu", pitch_velocity_, kNaN);
        register_output("/gimbal/yaw/velocity_imu", yaw_velocity_, kNaN);
        register_output("/chassis/yaw/velocity_imu", chassis_yaw_velocity_, kNaN);
        register_output("/remote/joystick/left", gimbal_joystick_, Eigen::Vector2d::Zero());
        register_output("/remote/mouse/velocity", mouse_velocity_, Eigen::Vector2d::Zero());
        register_output("/remote/mouse", mouse_, rmcs_msgs::Mouse::zero());

        register_output("/remote/joystick/right", joystick_, Eigen::Vector2d::Zero());
        register_output("/remote/switch/left", switch_left_, rmcs_msgs::Switch::UNKNOWN);
        register_output("/remote/switch/right", switch_right_, rmcs_msgs::Switch::UNKNOWN);
        register_output("/remote/keyboard", keyboard_, rmcs_msgs::Keyboard::zero());
        register_output("/remote/rotary_knob", knob_, 0.0);
        register_output("/chassis/gimbal_yaw/angle", yaw_angle_, 0.0);
        register_output("/chassis/alignment_rotation_ratio", alignment_ratio_, 0.0);
        if (chassis_enabled_) {
            if (serial_2.empty())
                throw std::invalid_argument("chassis.enabled requires motor_2.board_serial");
            if (yaw_follow_ && !yaw_follow_->zero_encoder_count)
                RCLCPP_WARN(
                    get_logger(),
                    "Chassis translation waits for chassis.yaw_follow.zero_encoder_count. "
                    "Align the gimbal with the chassis front and read the yaw encoder log.");
        }

        const bool shared_board = board_mode_ == BoardMode::kBoth && serial_2.empty();
        if (board_mode_ != BoardMode::kBoard2)
            board_1_ = std::make_unique<CanBoard>(
                serial_1, pitch_motor_, shared_board ? &yaw_motor_ : nullptr, nullptr, false,
                &gimbal_imu_);
        if (board_mode_ != BoardMode::kBoard1 && !shared_board)
            board_2_ = std::make_unique<CanBoard>(
                serial_2, yaw_motor_, motor_m2006_ ? &motor_m2006_->motor() : nullptr,
                chassis_enabled_ ? &chassis_ : nullptr, true);
    }

    void update() override {
        const auto input = (board_2_ ? board_2_ : board_1_)->read_commands();
        update_remote(input);

        const auto body_yaw_rate = board_2_ ? board_2_->yaw_rate() : std::nullopt;
        const auto relative_yaw = update_gimbal_feedback();
        update_auxiliary_motor(input);
        update_chassis_feedback(input, relative_yaw, body_yaw_rate);
    }

private:
    static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

    void update_remote(const ManualCommands& input) {
        *switch_left_ = input.s2;
        *switch_right_ = input.s1;
        *joystick_ = input.chassis_motion;
        *gimbal_joystick_ = input.gimbal_motion;
        *mouse_velocity_ = input.mouse_velocity;
        *mouse_ = input.mouse;
        *keyboard_ = input.keyboard;
        *knob_ = input.rotary_knob;
    }

    std::optional<double> update_gimbal_feedback() {
        pitch_motor_.update_status();
        yaw_motor_.update_status();
        const bool pitch_motor_online = board_1_ && pitch_motor_.alive();
        const bool yaw_motor_online = board_mode_ != BoardMode::kBoard1 && yaw_motor_.alive();

        double yaw_velocity = kNaN;
        double pitch_velocity = kNaN;
        const bool imu_online = board_1_ && gimbal_imu_.update(*tf_, yaw_velocity, pitch_velocity);
        if (board_1_ && !imu_online)
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "Gimbal control is waiting for fresh upper-board IMU feedback");
        *pitch_available_ = pitch_motor_online && imu_online;
        *yaw_available_ = yaw_motor_online && imu_online;
        *pitch_velocity_ = *pitch_available_ ? pitch_velocity : kNaN;
        *yaw_velocity_ = *yaw_available_ ? yaw_velocity : kNaN;

        if (pitch_motor_online && !pitch_zero_ && !startup_pitch_angle_)
            startup_pitch_angle_ = pitch_motor_.angle();
        const double pitch = pitch_motor_.angle() - startup_pitch_angle_.value_or(0.0);

        using namespace rmcs_description;
        tf_->set_state<GimbalCenterLink, YawLink>(yaw_motor_.angle());
        tf_->set_state<YawLink, PitchLink>(pitch);

        if (board_mode_ != BoardMode::kBoard2) {
            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "GM6020 ID 1 CAN1 feedback: %s | pitch encoder raw=%d "
                "stick_x=%+.3f imu_online=%d pitch_available=%d",
                pitch_motor_online ? "0x205 received" : "no recent 0x205",
                pitch_motor_.last_raw_angle(), gimbal_joystick_->x(),
                static_cast<int>(imu_online), static_cast<int>(*pitch_available_));
        }
        if (yaw_motor_online) {
            constexpr double kRadPerSecToRpm = 60.0 / (2.0 * std::numbers::pi);
            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "GM6020 ID 2 CAN1 feedback 0x206: yaw encoder raw=%d | "
                "stick=%+.3f speed=%+.1f rpm prev_cmd=%+.3f",
                yaw_motor_.last_raw_angle(), gimbal_joystick_->y(),
                yaw_motor_.velocity() * kRadPerSecToRpm, yaw_motor_.control_torque());
        }
        return gimbal_yaw_in_chassis(yaw_motor_online);
    }

    void update_auxiliary_motor(const ManualCommands& input) {
        if (motor_m2006_) {
            const bool distance_ok = !m2006_distance_gate_ || m2006_distance_gate_->in_range();
            motor_m2006_->update(input.run_m2006 && distance_ok);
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
    }

    void update_chassis_feedback(
        const ManualCommands& input, std::optional<double> relative_yaw,
        std::optional<double> body_yaw_rate) {
        if (chassis_rotation_enabled() && !body_yaw_rate)
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "Chassis yaw rotation is waiting for the second C board IMU");
        *chassis_yaw_velocity_ = body_yaw_rate.value_or(kNaN);
        *yaw_angle_ = relative_yaw.value_or(kNaN);
        chassis_.update_feedback();
        *alignment_ratio_ =
            chassis_
                .calculate_rotation_ratio(
                    rmcs_msgs::remote_control_enabled(input.s2, input.s1) && chassis_.all_alive()
                        ? relative_yaw
                        : std::nullopt,
                    body_yaw_rate)
                .value_or(0.0);
    }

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
        return chassis_enabled_ && yaw_follow_ && yaw_follow_->rotate_chassis
            && yaw_follow_->zero_encoder_count;
    }

    static std::optional<int> read_pitch_zero(rclcpp::Node& node) {
        const auto zero = node.get_parameter_or("pitch_motor_zero_point", std::int64_t{-1});
        if (zero < -1 || zero >= 8192)
            throw std::invalid_argument("pitch_motor_zero_point must be -1 or between 0 and 8191");
        return zero == -1 ? std::nullopt : std::optional{static_cast<int>(zero)};
    }

    static device::DjiMotor::Config
        pitch_motor_config(rclcpp::Node& node, std::optional<int> zero) {
        device::DjiMotor::Config config{device::DjiMotor::Type::kGM6020Voltage, 1};
        config.enable_multi_turn_angle().set_encoder_zero_point(zero.value_or(0));
        if (node.get_parameter_or("pitch_motor_reversed", false))
            config.set_reversed();
        return config;
    }

    static device::DjiMotor::Config yaw_motor_config(const std::optional<YawFollow>& follow) {
        device::DjiMotor::Config config{device::DjiMotor::Type::kGM6020Voltage, 2};
        config.enable_multi_turn_angle().set_encoder_zero_point(
            follow ? follow->zero_encoder_count.value_or(0) : 0);
        if (follow && follow->direction < 0)
            config.set_reversed();
        return config;
    }

    std::optional<double> gimbal_yaw_in_chassis(bool yaw_motor_online) const {
        if (!yaw_follow_)
            return 0.0;
        if (!yaw_follow_->zero_encoder_count || !yaw_motor_online)
            return std::nullopt;
        return std::remainder(yaw_motor_.angle(), 2.0 * std::numbers::pi);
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

    class AuxiliaryMotor {
    public:
        AuxiliaryMotor(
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

        void set_torque_limit(rclcpp::Node& node, const std::string& name, double default_value) {
            const double torque_limit = read_number_parameter(node, name, default_value);
            if (!(torque_limit >= 0.0 && torque_limit <= motor_.max_torque()))
                throw std::invalid_argument(
                    name + " must be between 0 and the driver torque limit ("
                    + std::to_string(motor_.max_torque()) + " N*m)");
            speed_pid_.output_min = -torque_limit;
            speed_pid_.output_max = torque_limit;
        }

        void update(bool requested) {
            motor_.update_status();
            requested = requested && motor_.alive();
            if (requested != running_)
                speed_pid_.reset();

            *control_torque_ = requested ? speed_pid_.update(jog_velocity_ - motor_.velocity()) : 0.0;
            running_ = requested;
        }

        device::DjiMotor& motor() { return motor_; }

    private:
        const double jog_velocity_;
        controller::pid::PidCalculator speed_pid_;
        bool running_ = false;
        OutputInterface<double> control_torque_;
        device::DjiMotor motor_;
    };

    class Chassis {
    public:
        Chassis(MiniInfantry1& hardware, Command& command, bool rotate_with_yaw) {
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

            constexpr std::array wheel_names{
                "/chassis/right_front_wheel", "/chassis/left_front_wheel",
                "/chassis/left_back_wheel", "/chassis/right_back_wheel"};
            auto reversed = hardware.get_parameter_or(
                "chassis.wheel_reversed", std::vector<bool>{true, true, true, true});
            if (reversed.size() != wheels_.size())
                throw std::invalid_argument("chassis.wheel_reversed needs four CAN ID entries");
            for (std::size_t i = 0; i < wheels_.size(); ++i) {
                device::DjiMotor::Config config{
                    device::DjiMotor::Type::kM3508, static_cast<std::uint8_t>(i + 1)};
                if (reversed[i])
                    config.set_reversed();
                wheels_[i].emplace(
                    hardware, command, wheel_names[i], config.enable_multi_turn_angle());
            }
        }

        void update_feedback() {
            for (auto& wheel : wheels_)
                wheel->update_status();
        }

        bool all_alive() const {
            return std::ranges::all_of(wheels_, [](const auto& wheel) { return wheel->alive(); });
        }

        device::CanPacket8 command_packet() {
            auto packet = device::CanPacket8{0};
            for (auto& wheel : wheels_)
                packet << *wheel;
            return packet;
        }

        void store_status(std::uint32_t can_id, std::span<const std::byte> data) {
            for (auto& wheel : wheels_)
                if (wheel->match_then_store_status(can_id, data))
                    return;
        }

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

    private:
        std::optional<controller::pid::PidCalculator> rotation_pid_;
        double rotation_deadband_ = 0.0;
        double rotation_restart_ = 0.0;
        double rotation_rate_damping_ = 0.0;
        bool rotation_active_ = false;
        std::array<std::optional<device::DjiMotor>, 4> wheels_;
    };

    class CanBoard final : public librmcs::board::CBoard::Callback {
    public:
        CanBoard(
            std::string_view serial, device::DjiMotor& motor,
            device::DjiMotor* shared_motor = nullptr, Chassis* chassis = nullptr,
            bool track_chassis_yaw = false, MiniInfantryGimbalImu* gimbal_imu = nullptr)
            : motor_{motor}
            , shared_motor_{shared_motor}
            , chassis_{chassis}
            , gimbal_imu_{gimbal_imu}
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
            if (motor_.alive())
                packet << motor_;
            if (shared_motor_ && shared_motor_->alive())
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
            if (gimbal_imu_) {
                gimbal_imu_->store_accelerometer(data.x, data.y, data.z, data.timestamp_quarter_us);
                return;
            }
            if (!imu_)
                return;
            const auto timestamp = board_clock_lifter_.advance_timebase(data.timestamp_quarter_us);
            imu_->push_accelerometer_sample(data.x, data.y, data.z, timestamp);
        }

        void gyroscope_receive_callback(const View::ImuGyroscope& data) override {
            if (gimbal_imu_) {
                gimbal_imu_->store_gyroscope(data.x, data.y, data.z, data.timestamp_quarter_us);
                return;
            }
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
        MiniInfantryGimbalImu* gimbal_imu_;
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
    const bool chassis_enabled_;
    const std::optional<YawFollow> yaw_follow_;
    std::shared_ptr<Command> command_;
    const std::optional<int> pitch_zero_;
    std::optional<double> startup_pitch_angle_;
    device::DjiMotor pitch_motor_, yaw_motor_;
    std::optional<AuxiliaryMotor> motor_m2006_;
    std::optional<TagDistanceGate> m2006_distance_gate_;
    OutputInterface<rmcs_description::Tf> tf_;
    OutputInterface<bool> pitch_available_, yaw_available_;
    OutputInterface<double> pitch_velocity_, yaw_velocity_, chassis_yaw_velocity_;
    OutputInterface<Eigen::Vector2d> joystick_, gimbal_joystick_, mouse_velocity_;
    OutputInterface<rmcs_msgs::Mouse> mouse_;
    OutputInterface<rmcs_msgs::Switch> switch_left_, switch_right_;
    OutputInterface<rmcs_msgs::Keyboard> keyboard_;
    OutputInterface<double> knob_, yaw_angle_, alignment_ratio_;
    Chassis chassis_;
    MiniInfantryGimbalImu gimbal_imu_;
    std::unique_ptr<CanBoard> board_1_;
    std::unique_ptr<CanBoard> board_2_;
};

} // namespace rmcs_core::hardware

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::MiniInfantry1, rmcs_executor::Component)
