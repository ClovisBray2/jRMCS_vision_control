#include <algorithm>
#include <chrono>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/mouse.hpp>
#include <rmcs_msgs/switch.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>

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
          //① 构造 solver，并传入 pitch 机械限位:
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

        for (const auto& motor_ : depond_motors_) {
            auto motor_alive_input = std::make_unique<InputInterface<bool>>();
            register_input(motor_ + "/alive", *motor_alive_input);
            depond_motor_alive_inputs_[motor_] = std::move(motor_alive_input);
        }

        register_input("/remote/joystick/left", joystick_left_);
        register_input("/remote/switch/right", switch_right_);
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/mouse/velocity", mouse_velocity_);     //鼠标本帧移动增量`(dx, dy)`
        register_input("/remote/mouse", mouse_);

        //自瞄输出“装甲板方向”
        register_input("/auto_aim/should_control", auto_aim_should_control_, false);         //自瞄说“我现在有可信目标”  bool
        register_input("/auto_aim/control_direction", auto_aim_control_direction_, false);   //目标方向的单位向量，默认 NaN   Eigen::Vector3d

        // Visual-tag aiming (rmcs::TagAimComponent, e.g. the dual-sentry camera bring-up test).
        // Optional: when no tag_aim producer exists, this path is simply never taken and the
        // controller behaves exactly as before. This path only points the gimbal at an ArUco tag;
        // it deliberately does not touch fire control / bullet feeding.
        //标签瞄准输出“ArUco 标签方向”
        //“不参与火控/发弹”
        register_input("/tag_aim/should_control", tag_aim_should_control_, false);
        register_input("/tag_aim/control_direction", tag_aim_control_direction_, false);

        register_output("/gimbal/yaw/control_angle_error", yaw_angle_error_, nan_);
        register_output("/gimbal/pitch/control_angle_error", pitch_angle_error_, nan_);

        //存入限位区间，并多读一路`/gimbal/yaw/angle` ，让求解器知道“当前转到哪了”
        two_axis_gimbal_solver.enable_yaw_limit(
            *this, get_parameter("yaw_upper_limit").as_double(),
            get_parameter("yaw_lower_limit").as_double());

        // 调试：确认 tag aim 输入是否有效、实际走哪个分支、读到的方向。
        tag_aim_debug_pub_ = create_publisher<std_msgs::msg::Bool>(
            "/debug/gimbal/tag_aim_should_control", rclcpp::QoS{ 1 });
        tag_aim_mode_pub_ = create_publisher<std_msgs::msg::Int32>(
            "/debug/gimbal/tag_aim_mode", rclcpp::QoS{ 1 });
        tag_aim_dir_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
            "/debug/gimbal/tag_aim_direction", rclcpp::QoS{ 1 });
    }

    void update() override {
        auto angle_error = calculate_angle_error();
        *yaw_angle_error_ = angle_error.yaw_angle_error;
        *pitch_angle_error_ = angle_error.pitch_angle_error;

        if (const auto now = std::chrono::steady_clock::now();
            now - last_debug_time_ >= std::chrono::milliseconds{ 20 }) {
            last_debug_time_ = now;
            std_msgs::msg::Bool should;
            should.data = tag_aim_should_control_.ready() && *tag_aim_should_control_;
            tag_aim_debug_pub_->publish(should);
            std_msgs::msg::Int32 mode;
            mode.data = debug_mode_;
            tag_aim_mode_pub_->publish(mode);
            if (tag_aim_control_direction_.ready()
                && tag_aim_control_direction_->allFinite()) {
                geometry_msgs::msg::Vector3Stamped dir;
                dir.header.stamp = get_clock()->now();
                dir.header.frame_id = "odom_imu";
                dir.vector.x = tag_aim_control_direction_->x();
                dir.vector.y = tag_aim_control_direction_->y();
                dir.vector.z = tag_aim_control_direction_->z();
                tag_aim_dir_pub_->publish(dir);
            }
        }
    }

    //在value和shift_control_clamp_中取得最小的，但符号位和原来的value一样
    double value_abs_clamp(double value) {
        return std::copysign(std::min(std::abs(value), shift_control_clamp_), value);
    }

    TwoAxisGimbalSolver::AngleError calculate_angle_error() {
        debug_mode_ = 0;
        //算“开机多久了”，将开机时间转换成一个纯数字
        const double elapsed =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - startup_time_)
                .count();
        if (elapsed < startup_delay_sec_)
            return two_axis_gimbal_solver.update(TwoAxisGimbalSolver::SetDisabled());

        auto switch_right = *switch_right_;
        auto switch_left = *switch_left_;

        using namespace rmcs_msgs;
        if ((switch_left == Switch::UNKNOWN || switch_right == Switch::UNKNOWN)
            || (switch_left == Switch::DOWN && switch_right == Switch::DOWN))
            return two_axis_gimbal_solver.update(TwoAxisGimbalSolver::SetDisabled());
            //直接返回Nan,不控制

        // Disable gimbal control while a depended motor is offline, otherwise a
        // stale feedback would drive the gimbal with an unbounded error.
        for (const auto& alive_input : depond_motor_alive_inputs_) {
            if (!**alive_input.second) {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000, "%s is not alive, disabling gimbal control.",
                    //“2000”：节流，防止一秒钟打印太多日志导致运行出错
                    alive_input.first.c_str());
                return two_axis_gimbal_solver.update(TwoAxisGimbalSolver::SetDisabled());
            }
        }

        //操作手想不想自瞄
        const auto auto_aim_requested = mouse_->right || switch_right == Switch::UP;
        //自瞄有没有目标
        const auto should_control = auto_aim_should_control_.ready() && *auto_aim_should_control_;
        //方向数值靠不靠谱
        const auto valid_control =
            auto_aim_control_direction_.ready() && auto_aim_control_direction_->allFinite();

        if (auto_aim_requested && should_control && valid_control) {
            debug_mode_ = 1;
            return two_axis_gimbal_solver.update(
                TwoAxisGimbalSolver::SetControlDirection(
                    OdomImu::DirectionVector(*auto_aim_control_direction_)));
        }

        // Visual-tag aiming is a hardware bring-up aid, so it ranks *below* armour auto-aim:
        // whenever a real target is available the gimbal follows it, and the tag path only takes
        // over when auto-aim is not engaged. TagAimComponent publishes should_control=true only
        // while it actually sees a tag, so without a tag (or with tag_aim not running) the manual
        // logic below is unchanged. No remote input is required by default because the point of
        // this mode is to verify that the gimbal can find and hold the tag; set
        // `tag_aim_requires_remote: true` to require the same right-mouse / right-switch-UP
        // intent as armour auto-aim.
        const auto tag_aim_should_control =
            tag_aim_should_control_.ready() && *tag_aim_should_control_;
        const auto tag_aim_valid =
            tag_aim_control_direction_.ready() && tag_aim_control_direction_->allFinite();
        if (tag_aim_should_control && tag_aim_valid
            && (!tag_aim_requires_remote_ || auto_aim_requested)) {
            debug_mode_ = 2;
            return two_axis_gimbal_solver.update(
                TwoAxisGimbalSolver::SetControlDirection(
                    OdomImu::DirectionVector(*tag_aim_control_direction_)));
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

    // 调试：0=手动/保持，1=装甲板自瞄，2=标签瞄准
    int debug_mode_ = 0;
    std::chrono::steady_clock::time_point last_debug_time_{};
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr tag_aim_debug_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr tag_aim_mode_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr tag_aim_dir_pub_;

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
