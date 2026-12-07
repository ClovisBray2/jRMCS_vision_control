#include <algorithm>
#include <chrono>
#include <string>
#include <vector>

#include <eigen3/Eigen/Geometry>
#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/qos.hpp>
#include <std_msgs/msg/bool.hpp>

#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_test {

/// 闭环测试用：静态 /tf。
///
/// 不依赖任何硬件（云台电机、IMU、板卡都不需要），在 PitchLink 坐标系下把
///   CameraLink（相机安装位置）
///   MuzzleLink（枪口/云台中心）
///   OdomImu（世界系，这里取与云台同姿态）
/// 的变换写死，供 rmcs::TagAimComponent 做 fast_tf 换算。
///
/// 参数（config/tag_aim_loop_test.yaml 的 `tag_aim_test_tf:` 块）：
///   camera_translation  相机在 pitch 系下的安装位置 [x, y, z]（米），默认与 dual_sentry 一致
///   muzzle_translation  枪口在 pitch 系下的安装位置 [x, y, z]（米），默认全 0
class MockTfComponent final
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    MockTfComponent()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)} {
        using namespace rmcs_description;

        register_output("/tf", tf_);

        const auto camera = get_parameter_or<std::vector<double>>(
            "camera_translation", std::vector<double>{ 0.084, 0.0, 0.048 });
        const auto muzzle = get_parameter_or<std::vector<double>>(
            "muzzle_translation", std::vector<double>{ 0.0, 0.0, 0.0 });
        if (camera.size() != 3 || muzzle.size() != 3) {
            throw std::runtime_error(
                "tag_aim_test: camera_translation / muzzle_translation 必须是 3 个数");
        }

        tf_->set_transform<PitchLink, CameraLink>(
            Eigen::Translation3d{ camera[0], camera[1], camera[2] });
        tf_->set_transform<PitchLink, MuzzleLink>(
            Eigen::Translation3d{ muzzle[0], muzzle[1], muzzle[2] });
        tf_->set_transform<PitchLink, OdomImu>(Eigen::Quaterniond::Identity());

        RCLCPP_INFO(
            get_logger(),
            "tag_aim_test tf: camera=(%.3f, %.3f, %.3f) m, muzzle=(%.3f, %.3f, %.3f) m (pitch 系)",
            camera[0], camera[1], camera[2], muzzle[0], muzzle[1], muzzle[2]);
    }

    void update() override {}

private:
    OutputInterface<rmcs_description::Tf> tf_;
};

/// 闭环测试用：把 rmcs::TagAimComponent 的内部接口转成 ROS 话题，方便外部脚本/测试校验。
///   /tag_aim/should_control     (bool)                 -> should_control_topic
///   /tag_aim/control_direction  (Eigen::Vector3d, odom) -> direction_topic
class AimBridgeComponent final
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    AimBridgeComponent()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)} {
        should_control_topic_ = get_parameter_or<std::string>(
            "should_control_topic", "/tag_aim_test/should_control");
        direction_topic_ =
            get_parameter_or<std::string>("direction_topic", "/tag_aim_test/control_direction");
        publish_rate_ = std::max(get_parameter_or<double>("publish_rate", 20.0), 1.0);

        register_input("/tag_aim/should_control", should_control_);
        register_input("/tag_aim/control_direction", control_direction_);

        should_control_pub_ =
            create_publisher<std_msgs::msg::Bool>(should_control_topic_, rclcpp::QoS{ 1 });
        direction_pub_ =
            create_publisher<geometry_msgs::msg::Vector3>(direction_topic_, rclcpp::QoS{ 1 });
        last_publish_time_ = std::chrono::steady_clock::now();

        RCLCPP_INFO(
            get_logger(), "tag_aim_test bridge: -> %s, %s (%.1f Hz)",
            should_control_topic_.c_str(), direction_topic_.c_str(), publish_rate_);
    }

    void update() override {
        const auto now = std::chrono::steady_clock::now();
        if (now - last_publish_time_ < std::chrono::duration<double>{ 1.0 / publish_rate_ })
            return;
        last_publish_time_ = now;

        std_msgs::msg::Bool control;
        control.data = *should_control_;
        should_control_pub_->publish(control);

        geometry_msgs::msg::Vector3 direction;
        direction.x = (*control_direction_)[0];
        direction.y = (*control_direction_)[1];
        direction.z = (*control_direction_)[2];
        direction_pub_->publish(direction);
    }

private:
    std::string should_control_topic_;
    std::string direction_topic_;
    double publish_rate_ = 20.0;

    InputInterface<bool> should_control_;
    InputInterface<Eigen::Vector3d> control_direction_;

    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr should_control_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr direction_pub_;

    std::chrono::steady_clock::time_point last_publish_time_{};
};

} // namespace rmcs_test

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_test::MockTfComponent, rmcs_executor::Component)
PLUGINLIB_EXPORT_CLASS(rmcs_test::AimBridgeComponent, rmcs_executor::Component)
