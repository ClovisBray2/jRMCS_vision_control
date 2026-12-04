#pragma once

#include <atomic>
#include <chrono>
#include <string>

#include <rclcpp/node.hpp>
#include <rclcpp/qos.hpp>
#include <std_msgs/msg/bool.hpp>

namespace rmcs_core::hardware {

class TagDistanceGate {
public:
    TagDistanceGate(rclcpp::Node& node, const std::string& topic)
        : subscription_{node.create_subscription<std_msgs::msg::Bool>(
              topic, rclcpp::QoS{1}.best_effort(), [this](const std_msgs::msg::Bool& status) {
                  valid_until_.store(
                      status.data ? Clock::now() + kTimeout : Clock::time_point::min(),
                      std::memory_order_relaxed);
              })} {}

    bool in_range() const { return Clock::now() < valid_until_.load(std::memory_order_relaxed); }

private:
    using Clock = std::chrono::steady_clock;
    static constexpr auto kTimeout = std::chrono::milliseconds{250};

    std::atomic<Clock::time_point> valid_until_{Clock::time_point::min()};
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr subscription_;
};

} // namespace rmcs_core::hardware
