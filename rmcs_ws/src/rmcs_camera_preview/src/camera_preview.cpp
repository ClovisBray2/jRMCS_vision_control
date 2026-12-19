#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/qos.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/camera_frame.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace rmcs {

/// 将 AutoAimCapturerComponent 的内部相机帧事件转成 ROS sensor_msgs/Image，
/// 供 Foxglove(Image 面板) 预览。仅用于本机调试，不参与控制回路。
class CameraPreviewComponent final : public rmcs_executor::Component, public rclcpp::Node {
public:
    CameraPreviewComponent()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)} {
        const auto input_topic =
            get_parameter_or<std::string>("input_topic", "/gimbal/auto_aim/camera_frame");
        const auto output_topic =
            get_parameter_or<std::string>("output_topic", "/camera/image_raw");
        preview_fps_ = std::max(1.0, get_parameter_or<double>("preview_fps", 15.0));
        scale_ = std::clamp<std::uint32_t>(
            static_cast<std::uint32_t>(get_parameter_or<std::int64_t>("scale", 2)), 1, 8);
        period_ = std::chrono::duration<double>{ 1.0 / preview_fps_ };

        publisher_ = create_publisher<sensor_msgs::msg::Image>(
            output_topic, rclcpp::QoS{ rclcpp::KeepLast{ 1 } });

        register_input(input_topic, frame_input_, false);

        RCLCPP_INFO(
            get_logger(), "CameraPreview: '%s' -> '%s' (%0.1f fps, scale %u)", input_topic.c_str(),
            output_topic.c_str(), preview_fps_, static_cast<unsigned>(scale_));
    }

    void update() override { }

private:
    void on_frame(const std::shared_ptr<const rmcs_msgs::CameraFrame>& frame) {
        if (!frame)
            return;

        const auto now = std::chrono::steady_clock::now();
        if (now - last_publish_time_ < period_)
            return;
        last_publish_time_ = now;

        constexpr auto kInWidth  = rmcs_msgs::CameraFrame::kWidth;
        constexpr auto kInHeight = rmcs_msgs::CameraFrame::kHeight;

        const auto out_width  = kInWidth / scale_;
        const auto out_height = kInHeight / scale_;

        auto message          = sensor_msgs::msg::Image{ };
        // 图像时间戳用"曝光时刻"而不是"发布时刻"：排队晚处理的旧帧不会伪装成刚拍，
        // 下游（tag_detect -> tag_aim）据此判断目标新鲜度，避免把旧位置当新位置。
        const auto ros_now = get_clock()->now();
        message.header.stamp = ros_now;
        if (frame->exposure_timestamp.time_since_epoch().count() > 0) {
            const double exposure_age =
                std::chrono::duration<double>(now - frame->exposure_timestamp).count();
            // 允许很大的 age：越旧的帧越应该被判过期，不能重新盖成"现在"。
            if (std::isfinite(exposure_age) && exposure_age >= 0.0)
                message.header.stamp = ros_now - rclcpp::Duration::from_seconds(exposure_age);
        }
        message.header.frame_id = "camera";
        message.height        = out_height;
        message.width         = out_width;
        message.encoding      = "bgr8";
        message.is_bigendian  = 0;
        message.step          = out_width * 3;
        message.data.resize(static_cast<std::size_t>(out_width) * out_height * 3);

        const auto* source = reinterpret_cast<const std::uint8_t*>(frame->data.data());
        auto* destination  = message.data.data();
        for (std::uint32_t y = 0; y < out_height; ++y) {
            const auto* source_row = source
                                   + static_cast<std::size_t>(y) * scale_ * kInWidth * 3;
            for (std::uint32_t x = 0; x < out_width; ++x) {
                *destination++ = source_row[x * scale_ * 3 + 0];
                *destination++ = source_row[x * scale_ * 3 + 1];
                *destination++ = source_row[x * scale_ * 3 + 2];
            }
        }

        publisher_->publish(std::move(message));
    }

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
    double preview_fps_ = 15.0;
    std::uint32_t scale_ = 2;
    std::chrono::duration<double> period_ { 1.0 / 15.0 };
    std::chrono::steady_clock::time_point last_publish_time_ { };

    QueuedEventInputInterface<std::shared_ptr<const rmcs_msgs::CameraFrame>> frame_input_ {
        8,
        [this](std::shared_ptr<const rmcs_msgs::CameraFrame>&& frame) {
            if (frame)
                on_frame(frame);
        },
    };
};

} // namespace rmcs

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs::CameraPreviewComponent, rmcs_executor::Component)
