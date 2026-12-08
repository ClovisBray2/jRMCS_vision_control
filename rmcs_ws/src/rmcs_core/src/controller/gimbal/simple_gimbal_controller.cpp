#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/mouse.hpp>
#include <rmcs_msgs/switch.hpp>

#include "controller/gimbal/two_axis_gimbal_solver.hpp"

namespace rmcs_core::controller::gimbal {

using namespace rmcs_description;

class SimpleGimbalController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    SimpleGimbalController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , two_axis_gimbal_solver{
              *this,
              get_parameter("upper_limit").as_double(),
              get_parameter("lower_limit").as_double(),
              get_parameter_or("pitch_limits_enabled", true),
          } {
        get_parameter("shift_control_clamp", shift_control_clamp_);
        get_parameter("joystick_left_bias_y", joystick_left_bias_y_);
        get_parameter("joystick_left_bias_x", joystick_left_bias_x_);
        get_parameter("depond_motors", depond_motors_);
        // 视觉标签瞄准是否也要按住右键/右拨杆 UP（默认 false：看到标签就自动接管，
        // 便于装车后验证「识别 + 瞄准」；比赛/实弹调试时可设为 true）。
        tag_aim_requires_remote_ = get_parameter_or("tag_aim_requires_remote", false);
        hold_current_on_enable_ = get_parameter_or("hold_current_on_enable", false);
        manual_yaw_error_limit_ = read_manual_error_limit("manual_yaw_error_limit_deg", 180.0);
        manual_pitch_error_limit_ = read_manual_error_limit("manual_pitch_error_limit_deg", 90.0);

        for (const auto& motor_ : depond_motors_) {
            auto motor_alive_input = std::make_unique<InputInterface<bool>>();
            register_input(motor_ + "/alive", *motor_alive_input);
            depond_motor_alive_inputs_[motor_] = std::move(motor_alive_input);
        }

        register_input("/remote/joystick/left", joystick_left_);
        register_input("/remote/switch/right", switch_right_);
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/mouse/velocity", mouse_velocity_);
        register_input("/remote/mouse", mouse_);

        register_input("/gimbal/yaw/available", yaw_available_, false);
        register_input("/gimbal/pitch/available", pitch_available_, false);

        register_input("/auto_aim/should_control", auto_aim_should_control_, false);
        register_input("/auto_aim/control_direction", auto_aim_control_direction_, false);

        // Visual-tag aiming (rmcs::TagAimComponent, e.g. the dual-sentry camera bring-up test).
        // Optional: when no tag_aim producer exists, this path is simply never taken and the
        // controller behaves exactly as before. This path only points the gimbal at an ArUco tag;
        // it deliberately does not touch fire control / bullet feeding.
        register_input("/tag_aim/should_control", tag_aim_should_control_, false);
        register_input("/tag_aim/control_direction", tag_aim_control_direction_, false);

        register_output("/gimbal/yaw/control_angle_error", yaw_angle_error_, nan_);
        register_output("/gimbal/pitch/control_angle_error", pitch_angle_error_, nan_);

        two_axis_gimbal_solver.enable_yaw_limit(
            *this, get_parameter("yaw_upper_limit").as_double(),
            get_parameter("yaw_lower_limit").as_double());
    }

    void update() override {
        const bool yaw_available = !yaw_available_.ready() || *yaw_available_;
        const bool pitch_available = !pitch_available_.ready() || *pitch_available_;
        if (hold_current_on_enable_
            && (yaw_available != last_yaw_available_ || pitch_available != last_pitch_available_))
            disable_control();
        last_yaw_available_ = yaw_available;
        last_pitch_available_ = pitch_available;
        const auto angle_error = yaw_available || pitch_available
                                   ? calculate_angle_error()
                                   : disable_control();
        *yaw_angle_error_ = yaw_available ? angle_error.yaw_angle_error : nan_;
        *pitch_angle_error_ = pitch_available ? angle_error.pitch_angle_error : nan_;
    }

    double value_abs_clamp(double value) {
        return std::copysign(std::min(std::abs(value), shift_control_clamp_), value);
    }

    TwoAxisGimbalSolver::AngleError calculate_angle_error() {
        auto switch_right = *switch_right_;
        auto switch_left = *switch_left_;

        using namespace rmcs_msgs;
        if (!remote_control_enabled(switch_left, switch_right))
            return disable_control();

        // Disable gimbal control while a depended motor is offline, otherwise a
        // stale feedback would drive the gimbal with an unbounded error.
        for (const auto& alive_input : depond_motor_alive_inputs_) {
            if (!**alive_input.second) {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000, "%s is not alive, disabling gimbal control.",
                    alive_input.first.c_str());
                return disable_control();
            }
        }

        const auto auto_aim_requested = mouse_->right || switch_right == Switch::UP;
        const auto should_control = auto_aim_should_control_.ready() && *auto_aim_should_control_;
        const auto valid_control =
            auto_aim_control_direction_.ready() && auto_aim_control_direction_->allFinite();

        // Visual-tag aiming takes precedence over armour auto-aim while a tag is in view: the
        // TagAimComponent publishes should_control=true only when it actually sees the tag, so
        // without a tag (or with tag_aim not running) the gimbal falls through to the manual /
        // armour auto-aim logic below. By default no remote input is required for tag aiming
        // because the whole point of this mode is to verify that the gimbal can find and hold
        // the tag; set `tag_aim_requires_remote: true` to require the same right-mouse /
        // right-switch-UP intent as armour auto-aim.
        const auto tag_aim_should_control =
            tag_aim_should_control_.ready() && *tag_aim_should_control_;
        const auto tag_aim_valid =
            tag_aim_control_direction_.ready() && tag_aim_control_direction_->allFinite();
        if (tag_aim_should_control && tag_aim_valid
            && (!tag_aim_requires_remote_ || auto_aim_requested)) {
            tag_was_controlling_ = true;
            return two_axis_gimbal_solver.update(
                TwoAxisGimbalSolver::SetControlDirection(
                    OdomImu::DirectionVector(*tag_aim_control_direction_)));
        }

        if (std::exchange(tag_was_controlling_, false) && hold_current_on_enable_)
            disable_control();

        if (auto_aim_requested && should_control && valid_control) {
            return two_axis_gimbal_solver.update(
                TwoAxisGimbalSolver::SetControlDirection(
                    OdomImu::DirectionVector(*auto_aim_control_direction_)));
        }

        if (!two_axis_gimbal_solver.enabled() && !hold_current_on_enable_)
            return two_axis_gimbal_solver.update(TwoAxisGimbalSolver::SetToLevel());

        constexpr double joystick_sensitivity = 0.004;
        constexpr double mouse_sensitivity = 0.5;

        double yaw_shift = value_abs_clamp(
            joystick_sensitivity * (joystick_left_->y() - joystick_left_bias_y_)
            + mouse_sensitivity * mouse_velocity_->y());
        double pitch_shift = value_abs_clamp(
            -joystick_sensitivity * (joystick_left_->x() - joystick_left_bias_x_)
            + mouse_sensitivity * mouse_velocity_->x());

        return two_axis_gimbal_solver.update(TwoAxisGimbalSolver::SetControlShift(
            yaw_shift, pitch_shift, manual_yaw_error_limit_, manual_pitch_error_limit_));
    }

private:
    double read_manual_error_limit(const std::string& parameter, double max_deg) {
        const double limit_deg = get_parameter_or(parameter, 0.0);
        if (!std::isfinite(limit_deg) || limit_deg < 0.0 || limit_deg >= max_deg)
            throw std::invalid_argument(
                parameter + " must be in [0, " + std::to_string(max_deg) + ")");
        return limit_deg > 0.0 ? limit_deg * (std::numbers::pi / 180.0) : std::numbers::pi;
    }

    TwoAxisGimbalSolver::AngleError disable_control() {
        tag_was_controlling_ = false;
        return two_axis_gimbal_solver.update(TwoAxisGimbalSolver::SetDisabled());
    }

    static constexpr double nan_ = std::numeric_limits<double>::quiet_NaN();

    InputInterface<Eigen::Vector2d> joystick_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;
    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<Eigen::Vector2d> mouse_velocity_;
    InputInterface<rmcs_msgs::Mouse> mouse_;
    InputInterface<bool> yaw_available_, pitch_available_;

    InputInterface<bool> auto_aim_should_control_;
    InputInterface<Eigen::Vector3d> auto_aim_control_direction_;

    // Optional visual-tag aiming inputs published by rmcs::TagAimComponent
    // (rmcs_camera_preview; fed by tag_detect.py's /tag_detect/markers).
    InputInterface<bool> tag_aim_should_control_;
    InputInterface<Eigen::Vector3d> tag_aim_control_direction_;
    bool tag_aim_requires_remote_ = false;
    bool hold_current_on_enable_ = false;
    bool tag_was_controlling_ = false;
    bool last_yaw_available_ = false;
    bool last_pitch_available_ = false;

    TwoAxisGimbalSolver two_axis_gimbal_solver;

    OutputInterface<double> yaw_angle_error_, pitch_angle_error_;

    double joystick_left_bias_y_ = 0.0;
    double joystick_left_bias_x_ = 0.0;
    double shift_control_clamp_ = 0.01;
    double manual_yaw_error_limit_ = std::numbers::pi;
    double manual_pitch_error_limit_ = std::numbers::pi;
    std::vector<std::string> depond_motors_ = {};
    std::map<std::string, std::unique_ptr<InputInterface<bool>>> depond_motor_alive_inputs_ = {};
};

} // namespace rmcs_core::controller::gimbal

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::gimbal::SimpleGimbalController, rmcs_executor::Component)
