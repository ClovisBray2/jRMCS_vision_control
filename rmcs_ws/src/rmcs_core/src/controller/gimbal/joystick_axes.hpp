#pragma once

#include <eigen3/Eigen/Core>

namespace rmcs_core::controller::gimbal {

struct JoystickAxes {
    double yaw;
    double pitch;
};

inline JoystickAxes
    joystick_axes(const Eigen::Vector2d& centered_left_stick, double sensitivity = 1.0) {
    return {sensitivity * centered_left_stick.y(), -sensitivity * centered_left_stick.x()};
}

} // namespace rmcs_core::controller::gimbal
