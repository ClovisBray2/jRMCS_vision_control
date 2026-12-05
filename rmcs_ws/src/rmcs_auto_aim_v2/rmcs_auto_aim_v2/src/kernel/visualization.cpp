#include "visualization.hpp"

#include "module/debug/visualization/stream_session.hpp"
#include "utility/math/conversion.hpp"
#include "utility/rclcpp/node.details.hpp"
#include "utility/rclcpp/visual/armor.hpp"
#include "utility/rclcpp/visual/arrow.hpp"
#include "utility/rclcpp/visual/lightbar.hpp"
#include "utility/rclcpp/visual/scalar.hpp"
#include "utility/rclcpp/visual/transform.hpp"
#include "utility/serializable.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <unordered_map>

#include <opencv2/imgproc.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/publisher.hpp>
#include <sensor_msgs/msg/image.hpp>

using namespace rmcs::kernel;
using namespace rmcs::util;

constexpr std::array kVideoTypes {
    "RTP_JEPG",
    "RTP_H264",
};

struct Visualization::Impl {
    static constexpr auto kCameraLink = "camera_link";
    static constexpr auto kOdomLink   = "odom_imu_link";

    using SessionConfig = debug::StreamSession::Config;
    using NormalResult  = std::expected<void, std::string>;

    struct Config : util::Serializable {
        util::integer_t framerate   = 80;
        util::string_t monitor_host = "localhost";
        util::string_t monitor_port = "5000";
        util::string_t stream_type  = "RTP_JEPG";

        bool enable_stream = true;
        bool drawable      = true;
        bool publishable   = true;

        static constexpr auto metas = std::tuple {
            // clang-format off
            &Config::framerate,               "framerate",
            &Config::monitor_host,            "monitor_host",
            &Config::monitor_port,            "monitor_port",
            &Config::stream_type,             "stream_type",
            &Config::enable_stream,           "enable_stream",
            &Config::drawable,                "drawable",
            &Config::publishable,             "publishable",
            // clang-format on
        };
    };

    Config config { };
    RclcppNode rclcpp { "visual" };
    rclcpp::Clock rclcpp_clock { RCL_STEADY_TIME };

    debug::StreamSession session;
    SessionConfig session_config;

    visual::DynamicTransform odom_transform { rclcpp };
    std::unique_ptr<visual::Arrow> aiming_direction;
    std::unordered_map<std::string, visual::Armors> armor_publishers;
    std::unordered_map<std::string, visual::Lightbars> lightbar_publishers;
    std::unordered_map<std::string, visual::Scalar> scalar_publishers;

    // 带检测框图像 → ROS 话题（供 Foxglove Image 面板显示），限流 + 2 倍降采样
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr annotated_image_publisher;
    std::chrono::steady_clock::time_point last_annotated_image_time { };

    bool is_initialized  = false;
    bool size_determined = false;

    std::vector<std::unique_ptr<IDrawable>> drawables;

    auto initialize(const YAML::Node& yaml) noexcept -> NormalResult {
        auto result = config.serialize(yaml);
        if (!result.has_value()) {
            return std::unexpected { result.error() };
        }
        rclcpp.set_pub_topic_prefix("/autoaim/");

        session.set_notifier([&](const auto& text) { rclcpp.info("{}", text); });

        // 用 {} 区分初始化的部分
        session_config.target.host = config.monitor_host;
        session_config.target.port = config.monitor_port;
        session_config.format.hz   = static_cast<int>(config.framerate);

        if (config.stream_type == kVideoTypes[0]) {
            session_config.type = debug::StreamType::RTP_JEPG;
        } else if (config.stream_type == kVideoTypes[1]) {
            session_config.type = debug::StreamType::RTP_H264;
        } else {
            return std::unexpected { "Unknown video type: " + config.stream_type };
        }

        aiming_direction = std::make_unique<visual::Arrow>(visual::Arrow::Config {
            .rclcpp = rclcpp,
            .name   = "aiming_direction",
            .tf     = kOdomLink,
        });

        is_initialized = true;
        return { };
    }

    auto initialized() const noexcept { return is_initialized; }

    auto send_image(cv::Mat& image) noexcept -> bool {
        if (!is_initialized) return false;

        if (config.drawable) {
            auto canvas = Canvas { image };
            for (const auto& drawable : drawables)
                drawable->use(canvas);
            drawables.clear();
        }

        // 带框图像单独发布到 ROS 供 Foxglove 的 Image 面板显示（与 RTP 调试流相互独立）
        publish_annotated_image(image);

        if (!config.enable_stream) return false;

        if (!size_determined) {
            session_config.format.w = image.cols;
            session_config.format.h = image.rows;

            if (auto result = session.open(session_config); !result) {
                rclcpp.error("Failed to open visualization session");
                rclcpp.error("  e: {}", result.error());
                return false;
            }
            rclcpp.info("Visualization session is opened");

            size_determined = true;
        }
        if (!session.opened()) return false;

        return session.push_frame(image);
    }

    auto publish_annotated_image(const cv::Mat& image) noexcept -> void {
        if (!config.publishable || image.empty()) return;

        const auto now = std::chrono::steady_clock::now();
        if (now - last_annotated_image_time < std::chrono::milliseconds { 100 }) return;
        last_annotated_image_time = now;

        cv::Mat scaled;
        cv::resize(
            image, scaled,
            cv::Size { std::max(1, image.cols / 2), std::max(1, image.rows / 2) }, 0, 0,
            cv::INTER_NEAREST);

        auto message            = sensor_msgs::msg::Image { };
        message.header.stamp    = rclcpp_clock.now();
        message.header.frame_id = kCameraLink;
        message.height          = static_cast<std::uint32_t>(scaled.rows);
        message.width           = static_cast<std::uint32_t>(scaled.cols);
        message.encoding        = "bgr8";
        message.is_bigendian    = 0;
        message.step            = static_cast<std::uint32_t>(scaled.cols * 3);
        message.data.resize(static_cast<std::size_t>(message.step) * message.height);
        std::memcpy(message.data.data(), scaled.data, message.data.size());

        if (!annotated_image_publisher) {
            annotated_image_publisher = rclcpp.details->make_pub<sensor_msgs::msg::Image>(
                rclcpp.get_pub_topic_prefix() + "annotated_image", qos::real_time);
        }
        annotated_image_publisher->publish(std::move(message));
    }

    auto draw_later(std::unique_ptr<IDrawable> drawable) -> void {
        if (is_initialized && config.drawable) {
            drawables.emplace_back(std::move(drawable));
        }
    }

    auto publish(std::span<const Armor3d> armors, const std::string& name) {
        if (!is_initialized || !config.publishable) return;
        auto iter = armor_publishers.find(name);
        if (iter == armor_publishers.end()) {
            auto config = visual::Armors::Config {
                .rclcpp = rclcpp,
                .name   = name,
                .tf     = kOdomLink,
            };
            iter = armor_publishers.emplace(name, std::move(config)).first;
        }
        iter->second.update(armors);
    }

    auto publish(std::span<const Lightbar3d> lightbars, const std::string& name) -> void {
        if (!is_initialized || !config.publishable) return;
        auto iter = lightbar_publishers.find(name);
        if (iter == lightbar_publishers.end()) {
            auto config = visual::Lightbars::Config {
                .rclcpp = rclcpp,
                .name   = name,
                .tf     = kOdomLink,
            };
            iter = lightbar_publishers.emplace(name, std::move(config)).first;
        }
        iter->second.update(lightbars);
    }
    auto publish(const Transform& t, const std::string& name) -> void {
        if (!is_initialized || !config.publishable) return;
        odom_transform.set_link(kOdomLink, name);
        odom_transform.publish(t);
    }

    auto publish(double value, const std::string& name) -> void {
        if (!is_initialized || !config.publishable) return;
        auto iter = scalar_publishers.find(name);
        if (iter == scalar_publishers.end()) {
            iter = scalar_publishers.emplace(name, visual::Scalar { rclcpp, name }).first;
        }
        iter->second.publish(value);
    }

    auto update_aiming_direction(double yaw, double pitch) const -> void {
        if (!is_initialized) return;
        if (!config.publishable) return;
        aiming_direction->move(Translation::kZero(), euler_to_quaternion(yaw, pitch, 0.0));
        aiming_direction->update();
    }

};

auto Visualization::initialize(const YAML::Node& yaml) noexcept
    -> std::expected<void, std::string> {
    return pimpl->initialize(yaml);
}

auto Visualization::initialized() const noexcept -> bool { return pimpl->initialized(); }

auto Visualization::update_image(cv::Mat& image) -> bool { return pimpl->send_image(image); }

auto Visualization::draw_later(std::unique_ptr<IDrawable> drawable) -> void {
    pimpl->draw_later(std::move(drawable));
}

auto Visualization::publish(std::span<const Armor3d> armors, const std::string& name) -> void {
    return pimpl->publish(armors, name);
}

auto Visualization::publish(std::span<const Lightbar3d> lightbars, const std::string& name)
    -> void {
    return pimpl->publish(lightbars, name);
}

auto Visualization::update_aiming_direction(double yaw, double pitch) const -> void {
    pimpl->update_aiming_direction(yaw, pitch);
}

auto Visualization::publish(const Transform& t, const std::string& name) -> void {
    pimpl->publish(t, name);
}

auto Visualization::publish(double value, const std::string& name) -> void {
    pimpl->publish(value, name);
}

Visualization::Visualization() noexcept
    : pimpl { std::make_unique<Impl>() } { }

Visualization::~Visualization() noexcept = default;
