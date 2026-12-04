#pragma once

#include <eigen3/Eigen/Geometry>

namespace rmcs_core::controller::chassis {

// Return the fraction of full travel in chassis axes (+x forward, +y left).
inline Eigen::Vector2d manual_translation_in_chassis(const Eigen::Vector2d& input, double yaw) {
    Eigen::Vector2d translation = Eigen::Rotation2Dd{yaw} * input;
    if (translation.squaredNorm() > 1.0)
        translation.normalize();
    return translation;
}

} // namespace rmcs_core::controller::chassis
