#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>

#include <rclcpp/node.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace rmcs_core::hardware {

class CameraTagFollow {
public:
    struct Command {
        double pitch;
        double yaw;
    };

    CameraTagFollow(rclcpp::Node& node, const std::string& topic)
        : frame_id_{node.get_parameter("camera_tag_follow.frame_id").as_string()}
        , gain_{node.get_parameter_or("camera_tag_follow.gain", 0.8)}
        , max_ratio_{node.get_parameter_or("camera_tag_follow.max_speed_ratio", 0.25)}
        , deadband_{node.get_parameter_or("camera_tag_follow.deadband_deg", 1.5) * (std::numbers::pi / 180.0)}
        , pitch_direction_{node.get_parameter_or("camera_tag_follow.pitch_direction", int64_t{1})}
        , yaw_direction_{node.get_parameter_or("camera_tag_follow.yaw_direction", int64_t{-1})} {
        if (frame_id_.empty() || !std::isfinite(gain_) || gain_ <= 0.0
            || !(max_ratio_ > 0.0 && max_ratio_ <= 1.0) || !std::isfinite(deadband_)
            || deadband_ < 0.0 || (pitch_direction_ != 1 && pitch_direction_ != -1)
            || (yaw_direction_ != 1 && yaw_direction_ != -1))
            throw std::invalid_argument("Invalid camera_tag_follow parameters");

        subscription_ = node.create_subscription<visualization_msgs::msg::MarkerArray>(
            topic, rclcpp::QoS{1}.best_effort(),
            [this](const visualization_msgs::msg::MarkerArray& frame) { update(frame); });
    }

    std::optional<Command> command() const {
        const std::lock_guard lock{mutex_};
        if (Clock::now() - last_frame_ >= kTimeout)
            return std::nullopt;
        return command_;
    }

private:
    using Clock = std::chrono::steady_clock;
    static constexpr auto kTimeout = std::chrono::milliseconds{250};

    double speed_ratio(double angle, double direction) const {
        if (std::abs(angle) <= deadband_)
            return 0.0;
        return std::clamp(direction * gain_ * angle, -max_ratio_, max_ratio_);
    }

    void update(const visualization_msgs::msg::MarkerArray& frame) {
        using visualization_msgs::msg::Marker;
        const auto received_at = Clock::now();
        std::optional<Command> next;
        double best_error = std::numeric_limits<double>::infinity();
        for (const auto& marker : frame.markers) {
            const auto& position = marker.pose.position;
            if (marker.header.frame_id != frame_id_ || marker.ns != "tag"
                || marker.type != Marker::CUBE || marker.action != Marker::ADD
                || !std::isfinite(position.x) || !std::isfinite(position.y)
                || !std::isfinite(position.z) || position.z <= 0.0)
                continue;

            // In the optical frame, x points right, y points down, and z points forward.
            const double yaw_error = std::atan2(position.x, position.z);
            const double pitch_error = std::atan2(position.y, position.z);
            const double error = std::hypot(yaw_error, pitch_error);
            if (error < best_error) {
                best_error = error;
                next = Command{
                    .pitch = speed_ratio(pitch_error, pitch_direction_),
                    .yaw = speed_ratio(yaw_error, yaw_direction_),
                };
            }
        }

        const std::lock_guard lock{mutex_};
        command_ = next;
        last_frame_ = received_at;
    }

    const std::string frame_id_;
    const double gain_;
    const double max_ratio_;
    const double deadband_;
    const int64_t pitch_direction_;
    const int64_t yaw_direction_;
    mutable std::mutex mutex_;
    Clock::time_point last_frame_{};
    std::optional<Command> command_;
    rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr subscription_;
};

} // namespace rmcs_core::hardware
