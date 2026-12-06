#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/chassis_mode.hpp>

namespace rmcs_core::controller::chassis {

// 调试专用：把 ROS 标准话题 /cmd_vel 映射成底盘速度指令。
// 配合 `ros2 run teleop_twist_keyboard teleop_twist_keyboard` 使用。
// 替代 ChassisController，绕过遥控器和模式机，只用于架空 / 低速调试。
//
// 键盘协议（teleop_twist_keyboard 自带）：
//   i / ,      前进 / 后退
//   j / l      左移 / 右移
//   u / o      斜向（同时含 x、y）
//   k          全部清零
//   q / z      整体加速 / 减速
//   w / x      只加 / 减线速度
//   e / c      只加 / 减角速度
class KeyboardChassisTeleop
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    KeyboardChassisTeleop()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)} {

        register_output("/chassis/angle", chassis_angle_, 0.0);
        register_output("/chassis/control_angle", chassis_control_angle_, 0.0);
        register_output("/chassis/control_velocity", control_velocity_);
        register_output("/chassis/control_mode", mode_, rmcs_msgs::ChassisMode::AUTO);
        register_output("/chassis/is_spinning_forward", is_spinning_forward_, false);

        translational_velocity_max_ = get_parameter_or("translational_velocity_max", 1.0);
        angular_velocity_max_ = get_parameter_or("angular_velocity_max", 2.0);
        command_timeout_seconds_ = get_parameter_or("command_timeout", 0.5);

        // best_effort 订阅可以同时兼容 reliable / best_effort 两种发布者。
        subscription_ = create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", rclcpp::QoS{1}.best_effort(),
            [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
                std::lock_guard<std::mutex> lock{command_mutex_};
                command_ = *msg;
                last_command_time_ = std::chrono::steady_clock::now();
                has_command_ = true;
            });
    }

    void update() override {
        geometry_msgs::msg::Twist command;
        bool fresh = false;
        {
            std::lock_guard<std::mutex> lock{command_mutex_};
            command = command_;
            fresh = has_command_
                 && (std::chrono::steady_clock::now() - last_command_time_)
                        < std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                            std::chrono::duration<double>{command_timeout_seconds_});
        }

        // 超时没新指令 → 全部输出 0，键盘断开也不会让车一直跑。
        double vx = 0.0, vy = 0.0, wz = 0.0;
        if (fresh) {
            vx = sanitize(command.linear.x, translational_velocity_max_);
            vy = sanitize(command.linear.y, translational_velocity_max_);
            wz = sanitize(command.angular.z, angular_velocity_max_);
        }

        control_velocity_->vector << vx, vy, wz;
        *mode_ = rmcs_msgs::ChassisMode::AUTO;
    }

private:
    static double sanitize(double value, double limit) {
        if (!std::isfinite(value))
            return 0.0;
        return std::clamp(value, -limit, limit);
    }

    OutputInterface<rmcs_description::BaseLink::DirectionVector> control_velocity_;
    OutputInterface<double> chassis_angle_;
    OutputInterface<double> chassis_control_angle_;
    OutputInterface<rmcs_msgs::ChassisMode> mode_;
    OutputInterface<bool> is_spinning_forward_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;

    std::mutex command_mutex_;
    geometry_msgs::msg::Twist command_;
    std::chrono::steady_clock::time_point last_command_time_{};
    bool has_command_{false};

    double translational_velocity_max_{1.0};
    double angular_velocity_max_{2.0};
    double command_timeout_seconds_{0.5};
};

} // namespace rmcs_core::controller::chassis

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::chassis::KeyboardChassisTeleop, rmcs_executor::Component)
