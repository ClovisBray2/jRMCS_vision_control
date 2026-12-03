#pragma once

#include <eigen3/Eigen/Core>
#include <rmcs_msgs/keyboard.hpp>
#include <rmcs_msgs/mouse.hpp>
#include <rmcs_msgs/switch.hpp>

namespace rmcs_core::hardware::device {

// 调试用虚拟遥控：没有真实遥控器时，用 ROS 话题驱动，作为 Dr16 / Vt13 之外的第三种输入源。
// 只在 dual_infantry_hardware.debug_remote_enable 为 true 时由 DualInfantry 创建。
//
// 四个开关的含义：
//   friction = 1 → keyboard.v = 1。摩擦轮控制器在 v 的上升沿翻转开关。
//   attack   = 1 → mouse.left = 1 且左拨杆 DOWN。拨弹盘据此出弹。
//   track    = 1 → mouse.right = 1。自瞄组件把鼠标右键当作跟踪意图（等价于右拨杆 UP）。
//   stop     = 1 → 双拨杆 DOWN。控制器执行 reset_all_controls()，摩擦轮和拨弹盘安全停转。
//   joystick_pitch = 虚拟左摇杆 x 轴，范围 [-1, 1]，用于键盘控制 pitch 目标角。
//   joystick_yaw   = 虚拟左摇杆 y 轴，范围 [-1, 1]，用于键盘控制 yaw 目标角。
class DebugRemote {
public:
    void set_friction(bool enabled) { friction_ = enabled; }
    void set_attack(bool enabled) { attack_ = enabled; }
    void set_track(bool enabled) { track_ = enabled; }
    void set_stop(bool enabled) { stop_ = enabled; }
    // 注意：键盘 W/S 的正方向与控制器内部摇杆约定相反，这里翻转一次，
    // 保证 W = 抬枪、S = 压枪。只影响调试虚拟遥控，比赛路径不受影响。
    void set_joystick_pitch(double value) { joystick_pitch_ = -value; }
    void set_joystick_yaw(double value) { joystick_yaw_ = value; }

    Eigen::Vector2d joystick_right() const { return Eigen::Vector2d::Zero(); }
    Eigen::Vector2d joystick_left() const { return Eigen::Vector2d{joystick_pitch_, joystick_yaw_}; }

    rmcs_msgs::Switch switch_right() const {
        return stop_ ? rmcs_msgs::Switch::DOWN : rmcs_msgs::Switch::MIDDLE;
    }
    rmcs_msgs::Switch switch_left() const {
        return (stop_ || attack_) ? rmcs_msgs::Switch::DOWN : rmcs_msgs::Switch::MIDDLE;
    }

    Eigen::Vector2d mouse_velocity() const { return Eigen::Vector2d::Zero(); }
    double mouse_wheel() const { return 0.0; }

    rmcs_msgs::Mouse mouse() const {
        auto mouse = rmcs_msgs::Mouse::zero();
        mouse.left = attack_ && !stop_;   // stop 优先，急停时不出弹
        mouse.right = track_ && !stop_;   // 右键 = 自瞄跟踪意图
        return mouse;
    }

    rmcs_msgs::Keyboard keyboard() const {
        auto keyboard = rmcs_msgs::Keyboard::zero();
        keyboard.v = friction_ && !stop_;
        return keyboard;
    }

private:
    bool friction_ = false;
    bool attack_ = false;
    bool track_ = false;
    bool stop_ = false;
    double joystick_pitch_ = 0.0;
    double joystick_yaw_ = 0.0;
};

} // namespace rmcs_core::hardware::device
