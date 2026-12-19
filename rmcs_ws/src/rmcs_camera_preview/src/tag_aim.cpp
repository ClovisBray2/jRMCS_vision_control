#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <numbers>
#include <optional>
#include <string>

#include <eigen3/Eigen/Geometry>
#include <fast_tf/fast_tf.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/subscription.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace rmcs {

/// 视觉标签（ArUco）瞄准组件。
///
/// 与 `scripts/tag_detect.py` 配合使用，不依赖自瞄的装甲板识别与火控链路：
///   tag_detect.py 在相机光学系（默认为 "camera"）里发布标签位姿
///     -> /tag_detect/markers   visualization_msgs/MarkerArray（Marker.CUBE，ns="tag"）
///   本组件订阅该话题，用 `/tf` 把标签中心换算到 odom_imu（与自瞄同一世界系），
///   再发布：
///     /tag_aim/should_control     bool                     看到标签时置 true
///     /tag_aim/control_direction  Eigen::Vector3d(odom_imu) 从枪口指向标签的单位方向
///   由 rmcs_core 的 SimpleGimbalController 消费，使云台 pitch_link 的 +x（= 枪口方向）
///   对准标签。**不做火控**：不预测、不算弹道、不发弹。
///
/// 另外把标签在 odom_imu 下的位置发布成 MarkerArray（默认 /tag_aim/marker）方便在
/// Foxglove 3D 面板里核对瞄准结果。
///
/// 参数（由 bringup 配置的 `tag_aim:` 参数块提供）：
///   markers_topic    默认 /tag_detect/markers
///   target_id        只瞄准指定 id 的标签，<0 表示自动选择最近的标签
///   min_distance     有效距离下限（米），默认 0.2
///   max_distance     有效距离上限（米），默认 8.0
///   smoothing        方向 EMA 平滑系数 0~1，1 表示不平滑，默认 0.35
///   deadband_deg     死区（度），与上次发布方向夹角小于该死区时保持不动，默认 0.3
///   max_direction_rate_deg  方向变化限速（度/秒），0 表示不限速，默认 0
///   release_timeout  多秒收不到标签就放开云台，默认 0.3
///   publish_marker   是否发布 /tag_aim/marker，默认 true
///   marker_topic     可视化 MarkerArray 话题，默认 /tag_aim/marker
///   optical_frame    标签位姿所在的光学系 frame 名，仅用于告警提示，默认 "camera"
class TagAimComponent final
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    TagAimComponent()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)} {
        markers_topic_ =
            get_parameter_or<std::string>("markers_topic", "/tag_detect/markers");
        target_id_ = get_parameter_or<std::int64_t>("target_id", -1);
        min_distance_ = get_parameter_or<double>("min_distance", 0.2);
        max_distance_ = get_parameter_or<double>("max_distance", 8.0);
        smoothing_ = std::clamp(get_parameter_or<double>("smoothing", 0.35), 0.01, 1.0);
        deadband_rad_ = std::max(get_parameter_or<double>("deadband_deg", 0.3), 0.0)
                      * std::numbers::pi / 180.0;
        max_direction_rate_ =
            std::max(get_parameter_or<double>("max_direction_rate_deg", 0.0), 0.0)
            * std::numbers::pi / 180.0;
        release_timeout_ = std::chrono::duration<double>{
            std::max(get_parameter_or<double>("release_timeout", 0.3), 0.0)
        };
        publish_marker_ = get_parameter_or<bool>("publish_marker", true);
        marker_topic_ = get_parameter_or<std::string>("marker_topic", "/tag_aim/marker");
        optical_frame_ = get_parameter_or<std::string>("optical_frame", "camera");

        register_input("/tf", tf_);
        register_output("/tag_aim/should_control", should_control_, false);
        register_output(
            "/tag_aim/control_direction", control_direction_, Eigen::Vector3d::UnitX());

        if (publish_marker_) {
            marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
                marker_topic_, rclcpp::QoS{ 1 });
        }

        // 调试：把最终控制方向原样发到 ROS，便于确认垂直分量是否随标签上下变化。
        direction_debug_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
            "/tag_aim/control_direction_debug", rclcpp::QoS{ 1 });

        marker_subscription_ = create_subscription<visualization_msgs::msg::MarkerArray>(
            markers_topic_, rclcpp::QoS{ 1 },
            [this](visualization_msgs::msg::MarkerArray::UniquePtr msg) {
                on_markers(*msg);
            });

        RCLCPP_INFO(
            get_logger(), "TagAim: '%s' -> /tag_aim/{should_control,control_direction}",
            markers_topic_.c_str());
    }

    void update() override {
        std::optional<Target> target;
        {
            std::lock_guard lock{ mutex_ };
            target = target_;
        }

        const auto now = std::chrono::steady_clock::now();
        double update_dt = std::chrono::duration<double>(now - last_update_time_).count();
        last_update_time_ = now;
        if (!(update_dt > 0.0))
            update_dt = 0.001;
        update_dt = std::clamp(update_dt, 1e-4, 0.05);

        // 目标年龄用消息里的曝光时间戳（不是收到时间）：晚到/排队的旧帧会立刻判为过期，
        // 不会把旧位置当成新目标。
        if (!target
            || (get_clock()->now() - target->stamp).seconds() > release_timeout_.count()) {
            *should_control_ = false;
            has_last_direction_ = false;
            has_published_ = false;
            has_target_odom_ = false;
            return;
        }

        if (!tf_.ready()) {
            // 没有 /tf（未接硬件板卡）时无法把相机方向换到 odom_imu，保持放手。
            *should_control_ = false;
            has_last_direction_ = false;
            has_published_ = false;
            has_target_odom_ = false;
            return;
        }

        // 每帧新检测只换算一次到 odom_imu 并缓存。
        // 反例：若每拍都用"相机系下的旧目标 + 当前 TF"重算，云台转动会让目标跟着转，
        // 云台越快目标越偏，形成正反馈（甩飞）。缓存 odom 点后目标在世界系静止。
        if (!has_target_odom_ || target->stamp != target_odom_stamp_) {
            // 标签中心在相机光学系下的位置 -> camera_link（pitch_link 的相机外参帧）
            // 光学系: x 右, y 下, z 前；camera_link: x 前, y 左, z 上。
            static const Eigen::Matrix3d kOpticalToCameraLink =
                (Eigen::Matrix3d() << 0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0)
                    .finished();
            const Eigen::Vector3d p_camera_link =
                kOpticalToCameraLink * target->position_optical;

            using namespace rmcs_description;
            const auto p_target_odom =
                fast_tf::cast<OdomImu>(CameraLink::Position{ p_camera_link }, *tf_);
            target_odom_ = *p_target_odom;
            target_odom_stamp_ = target->stamp;
            has_target_odom_ = true;
        }

        // 世界系（odom_imu）下：枪口指向标签的方向 = 标签位置 - 枪口原点位置。
        // 用枪口而不是相机原点，消除相机相对枪口 / pitch 轴的安装平移带来的固定偏角。
        using namespace rmcs_description;
        const auto p_muzzle_odom =
            fast_tf::cast<OdomImu>(MuzzleLink::Position{ Eigen::Vector3d::Zero() }, *tf_);

        Eigen::Vector3d direction = target_odom_ - *p_muzzle_odom;
        const double norm = direction.norm();
        if (!std::isfinite(norm) || norm < 1e-6) {
            *should_control_ = false;
            return;
        }
        direction /= norm;

        // 一阶 EMA 平滑，抑制检测抖动导致云台轻微抖动。
        if (has_last_direction_) {
            direction = (smoothing_ * direction + (1.0 - smoothing_) * last_direction_).normalized();
        }
        last_direction_ = direction;
        has_last_direction_ = true;

        // 死区：与上次发布方向的夹角很小时保持上次方向，避免云台在图像中心附近来回蹭。
        Eigen::Vector3d limited_direction = direction;
        const auto published_angle =
            std::acos(std::clamp(last_published_.dot(direction), -1.0, 1.0));
        if (has_published_ && published_angle < deadband_rad_)
            limited_direction = last_published_;

        // 方向跳变限幅：ArUco 单标记近距离会出现位姿翻转/抖动，单帧方向可能跳十几度。
        // 超过 max_direction_rate_ 的变化按斜坡走，避免云台被一次错误位姿甩出去。
        if (has_published_ && max_direction_rate_ > 0.0) {
            const auto target_angle =
                std::acos(std::clamp(last_published_.dot(limited_direction), -1.0, 1.0));
            const double max_step = max_direction_rate_ * update_dt;
            if (target_angle > max_step && target_angle > 1e-9) {
                const double t = max_step / target_angle;
                limited_direction =
                    (last_published_ * (1.0 - t) + limited_direction * t).normalized();
            }
        }

        last_published_ = limited_direction;
        has_published_ = true;
        *control_direction_ = limited_direction;
        *should_control_ = true;

        // 调试方向（约 50Hz）：z 分量应随标签上下移动而变化。
        if (const auto now_debug = std::chrono::steady_clock::now();
            now_debug - last_direction_debug_time_ >= std::chrono::milliseconds{ 20 }) {
            last_direction_debug_time_ = now_debug;
            geometry_msgs::msg::Vector3Stamped msg;
            msg.header.stamp = get_clock()->now();
            msg.header.frame_id = "odom_imu";
            msg.vector.x = (*control_direction_).x();
            msg.vector.y = (*control_direction_).y();
            msg.vector.z = (*control_direction_).z();
            direction_debug_pub_->publish(msg);
        }

        if (marker_pub_ && now - last_marker_time_ >= std::chrono::milliseconds{ 100 }) {
            last_marker_time_ = now;
            publish_marker(target_odom_, target->distance);
        }
    }

private:
    struct Target {
        Eigen::Vector3d position_optical{ Eigen::Vector3d::Zero() };
        double distance = 0.0;
        rclcpp::Time stamp{ 0, 0, RCL_ROS_TIME };
    };

    void on_markers(const visualization_msgs::msg::MarkerArray& msg) {
        // 使用消息里的曝光时间戳（tag_detect 从图像 header 复制到每个 marker）。
        // 没有有效时间戳时退回当前时间。
        rclcpp::Time stamp = now();
        if (!msg.markers.empty()) {
            const auto& header_stamp = msg.markers.front().header.stamp;
            if (header_stamp.sec != 0 || header_stamp.nanosec != 0)
                stamp = rclcpp::Time{ header_stamp };
        }

        std::optional<Target> best;
        for (const auto& marker : msg.markers) {
            if (marker.ns != "tag" || marker.type != visualization_msgs::msg::Marker::CUBE)
                continue;
            if (target_id_ >= 0 && marker.id != target_id_)
                continue;

            const Eigen::Vector3d position{
                marker.pose.position.x, marker.pose.position.y, marker.pose.position.z };
            const double distance = position.norm();
            if (!std::isfinite(distance) || distance < min_distance_ || distance > max_distance_)
                continue;

            if (marker.header.frame_id != optical_frame_ && !optical_frame_warned_) {
                optical_frame_warned_ = true;
                RCLCPP_WARN(
                    get_logger(),
                    "Tag marker frame is '%s', expected the camera optical frame '%s'; "
                    "direction may be wrong.",
                    marker.header.frame_id.c_str(), optical_frame_.c_str());
            }

            if (!best || distance < best->distance) {
                best = Target{ position, distance, stamp };
            }
        }

        // 只有本帧找到有效标签才更新目标。
        // 单帧漏检（或只误检到 id=17/22 等非目标标签）时保留上一帧的有效目标，
        // 由 release_timeout 统一决定何时放手；否则 should_control 会在一次漏检时
        // 立刻变 false，云台就在"放手/接管"之间反复跳，表现为跟随一顿一顿。
        std::lock_guard lock{ mutex_ };
        // 只接受比当前目标更新的帧：晚到的旧帧不能覆盖新结果。
        if (best && (!target_ || best->stamp >= target_->stamp))
            target_ = best;
    }

    void publish_marker(const Eigen::Vector3d& position, double distance) {
        visualization_msgs::msg::MarkerArray array;

        visualization_msgs::msg::Marker sphere;
        sphere.header.frame_id = "odom_imu";
        sphere.header.stamp = now();
        sphere.ns = "tag_aim";
        sphere.id = 0;
        sphere.type = visualization_msgs::msg::Marker::SPHERE;
        sphere.action = visualization_msgs::msg::Marker::ADD;
        sphere.pose.position.x = position.x();
        sphere.pose.position.y = position.y();
        sphere.pose.position.z = position.z();
        sphere.pose.orientation.w = 1.0;
        sphere.scale.x = 0.02;
        sphere.scale.y = 0.02;
        sphere.scale.z = 0.02;
        sphere.color.r = 1.0F;
        sphere.color.g = 0.2F;
        sphere.color.b = 0.2F;
        sphere.color.a = 0.9F;
        array.markers.push_back(sphere);

        visualization_msgs::msg::Marker text;
        text.header = sphere.header;
        text.ns = "tag_aim";
        text.id = 1;
        text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        text.action = visualization_msgs::msg::Marker::ADD;
        text.pose.position.x = position.x();
        text.pose.position.y = position.y();
        text.pose.position.z = position.z() + 0.04;
        text.pose.orientation.w = 1.0;
        text.scale.z = 0.05;
        text.color.r = 1.0F;
        text.color.g = 1.0F;
        text.color.b = 1.0F;
        text.color.a = 1.0F;
        char buffer[64];
        std::snprintf(buffer, sizeof(buffer), "tag %.2fm", distance);
        text.text = buffer;
        array.markers.push_back(text);

        marker_pub_->publish(array);
    }

    std::string markers_topic_;
    std::int64_t target_id_ = -1;
    double min_distance_ = 0.2;
    double max_distance_ = 8.0;
    double smoothing_ = 0.35;
    double deadband_rad_ = 0.3 * std::numbers::pi / 180.0;
    double max_direction_rate_ = 0.0;
    std::chrono::steady_clock::time_point last_update_time_{};
    std::chrono::duration<double> release_timeout_ { 0.3 };
    bool publish_marker_ = true;
    std::string marker_topic_ = "/tag_aim/marker";
    std::string optical_frame_ = "camera";
    bool optical_frame_warned_ = false;

    rmcs_executor::Component::InputInterface<rmcs_description::Tf> tf_;
    rmcs_executor::Component::OutputInterface<bool> should_control_;
    rmcs_executor::Component::OutputInterface<Eigen::Vector3d> control_direction_;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr direction_debug_pub_;
    std::chrono::steady_clock::time_point last_direction_debug_time_{};
    rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr marker_subscription_;

    std::mutex mutex_;
    std::optional<Target> target_;

    bool has_last_direction_ = false;
    Eigen::Vector3d last_direction_{ Eigen::Vector3d::UnitX() };
    bool has_published_ = false;
    // 目标点在 odom_imu 下的缓存（每次新检测更新一次），避免逐拍用当前 TF
    // 重算旧相机系目标导致云台转动时目标漂移。
    bool has_target_odom_ = false;
    Eigen::Vector3d target_odom_{ Eigen::Vector3d::Zero() };
    rclcpp::Time target_odom_stamp_{ 0, 0, RCL_ROS_TIME };
    Eigen::Vector3d last_published_{ Eigen::Vector3d::UnitX() };
    std::chrono::steady_clock::time_point last_marker_time_{};
};

} // namespace rmcs

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs::TagAimComponent, rmcs_executor::Component)
