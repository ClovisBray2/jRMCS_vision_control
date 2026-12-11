#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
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
              //pitch 的机械限位角（枪管最高/最低能到多少度）
              get_parameter("upper_limit").as_double(),
              get_parameter("lower_limit").as_double(),
          } {
        get_parameter("shift_control_clamp", shift_control_clamp_);    // 单帧最大转动量
        get_parameter("joystick_left_bias_y", joystick_left_bias_y_);  // 摇杆零点偏移（摇杆不推时可能不是精确 0）
        get_parameter("joystick_left_bias_x", joystick_left_bias_x_);
        get_parameter("depond_motors", depond_motors_);                // 依赖哪几个电机，掉线就停控

        // 启动保护：等 IMU/TF 稳定后再使能云台控制，避免开机瞬间目标跳变。
        // startup_hold_current=true 时，首次使能保持当前枪口方向，而不是转到水平。
        
        startup_delay_sec_ = get_parameter_or("startup_delay_sec", 0.0);         // 开机后等几秒再开始控制
        startup_hold_current_ = get_parameter_or("startup_hold_current", false); // 首次使能时"保持当前朝向"而不是"转到水平"
        startup_time_ = std::chrono::steady_clock::now();

        // 视觉标签瞄准是否也要按住右键/右拨杆 UP（默认 false：看到标签就自动接管，
        // 便于装车后验证「识别 + 瞄准」；比赛/实弹调试时可设为 true）。
        tag_aim_requires_remote_ = get_parameter_or("tag_aim_requires_remote", false);
        const double tag_time_constant =
            get_parameter_or("tag_aim_filter_time_constant", tag_aim_filter_time_constant_);
        if (std::isfinite(tag_time_constant) && tag_time_constant > 0.0)
            tag_aim_filter_time_constant_ = tag_time_constant;
        const double tag_target_rate =
            get_parameter_or("tag_aim_max_target_rate", tag_aim_max_target_rate_);
        if (std::isfinite(tag_target_rate) && tag_target_rate > 0.0)
            tag_aim_max_target_rate_ = tag_target_rate;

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
        auto angle_error = calculate_angle_error();
        *yaw_angle_error_ = angle_error.yaw_angle_error;
        *pitch_angle_error_ = angle_error.pitch_angle_error;
    }

    double value_abs_clamp(double value) {
        return std::copysign(std::min(std::abs(value), shift_control_clamp_), value);
    }

    TwoAxisGimbalSolver::AngleError calculate_angle_error() {
        const auto now = std::chrono::steady_clock::now();
        const double elapsed = std::chrono::duration<double>(now - startup_time_).count();
        if (elapsed < startup_delay_sec_)
            return disable_control();

        auto switch_right = *switch_right_;
        auto switch_left = *switch_left_;

        using namespace rmcs_msgs;
        if ((switch_left == Switch::UNKNOWN || switch_right == Switch::UNKNOWN)
            || (switch_left == Switch::DOWN && switch_right == Switch::DOWN)){
            RCLCPP_WARN_THROTTLE(                                                       // 进入拨杆停控分支时打印状态
                get_logger(), *get_clock(), 1000,                                       // 限制为最多每秒打印一次
                "Gimbal disabled: left=%d right=%d",                                   // 显示左右拨杆的原始枚举值
                static_cast<int>(switch_left), static_cast<int>(switch_right));          // 把枚举转换为可读的整数
            return disable_control();
        }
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
            tag_aim_control_direction_.ready() && tag_aim_control_direction_->allFinite()
            && !tag_aim_control_direction_->isZero(1e-9);

        RCLCPP_INFO_THROTTLE(                                                   // 定期打印丢标前后的输入
            get_logger(), *get_clock(), 500,                                    // 每 500 ms 最多打印一次
            "Pitch handoff: tag_valid=%d stick_x=%+.4f mouse_x=%+.4f",            // 显示标签状态、俯仰摇杆及鼠标输入
            static_cast<int>(tag_aim_should_control && tag_aim_valid),           // 1 表示有有效标签，0 表示已失效
            joystick_left_->x(), mouse_velocity_->x());                         // 读取零偏补偿前的俯仰输入

        if (tag_aim_should_control && tag_aim_valid
            && (!tag_aim_requires_remote_ || auto_aim_requested)) {
            // Hold the previous command on entry. Cap elapsed time so a stalled tick
            // cannot advance the target by the full duration of the stall.
            const double dt = std::min(
                std::chrono::duration<double>(now - last_tag_aim_update_.value_or(now)).count(),
                0.005);
            last_tag_aim_update_ = now;
            const double alpha = -std::expm1(-dt / tag_aim_filter_time_constant_);
            return two_axis_gimbal_solver.update(TwoAxisGimbalSolver::SetFilteredControlDirection{
                OdomImu::DirectionVector{*tag_aim_control_direction_}, alpha,
                tag_aim_max_target_rate_ * dt});
        }
        last_tag_aim_update_.reset();

        if (auto_aim_requested && should_control && valid_control) {
            return two_axis_gimbal_solver.update(
                TwoAxisGimbalSolver::SetControlDirection(
                    OdomImu::DirectionVector(*auto_aim_control_direction_)));
        }

        if (!two_axis_gimbal_solver.enabled()) {
            if (startup_hold_current_)
                return two_axis_gimbal_solver.update(
                    TwoAxisGimbalSolver::SetControlShift(0.0, 0.0));
            return two_axis_gimbal_solver.update(TwoAxisGimbalSolver::SetToLevel());
        }

        constexpr double joystick_sensitivity = 0.004;
        constexpr double mouse_sensitivity = 0.5;

        double yaw_shift = value_abs_clamp(
            joystick_sensitivity * (joystick_left_->y() - joystick_left_bias_y_)
            + mouse_sensitivity * mouse_velocity_->y());
        double pitch_shift = value_abs_clamp(
            -joystick_sensitivity * (joystick_left_->x() - joystick_left_bias_x_)
            + mouse_sensitivity * mouse_velocity_->x());

        return two_axis_gimbal_solver.update(
            TwoAxisGimbalSolver::SetControlShift(yaw_shift, pitch_shift));
    }

private:
    TwoAxisGimbalSolver::AngleError disable_control() {
        last_tag_aim_update_.reset();
        return two_axis_gimbal_solver.update(TwoAxisGimbalSolver::SetDisabled());
    }

    static constexpr double nan_ = std::numeric_limits<double>::quiet_NaN();

    InputInterface<Eigen::Vector2d> joystick_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;
    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<Eigen::Vector2d> mouse_velocity_;
    InputInterface<rmcs_msgs::Mouse> mouse_;

    InputInterface<bool> auto_aim_should_control_;
    InputInterface<Eigen::Vector3d> auto_aim_control_direction_;

    // Optional visual-tag aiming inputs published by rmcs::TagAimComponent
    // (rmcs_camera_preview; fed by tag_detect.py's /tag_detect/markers).
    InputInterface<bool> tag_aim_should_control_;
    InputInterface<Eigen::Vector3d> tag_aim_control_direction_;
    bool tag_aim_requires_remote_ = false;
    double tag_aim_filter_time_constant_ = 0.15; // seconds
    double tag_aim_max_target_rate_ = 0.60; // radians per second
    std::optional<std::chrono::steady_clock::time_point> last_tag_aim_update_;

    TwoAxisGimbalSolver two_axis_gimbal_solver;

    OutputInterface<double> yaw_angle_error_, pitch_angle_error_;

    double joystick_left_bias_y_ = 0.0;
    double joystick_left_bias_x_ = 0.0;
    double shift_control_clamp_ = 0.01;
    double startup_delay_sec_ = 0.0;
    bool startup_hold_current_ = false;
    std::chrono::steady_clock::time_point startup_time_;
    std::vector<std::string> depond_motors_ = {};
    std::map<std::string, std::unique_ptr<InputInterface<bool>>> depond_motor_alive_inputs_ = {};
};

} // namespace rmcs_core::controller::gimbal

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::gimbal::SimpleGimbalController, rmcs_executor::Component)
