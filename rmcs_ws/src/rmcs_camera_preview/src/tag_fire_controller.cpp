#include <algorithm>
#include <cmath>
#include <numbers>

#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/mouse.hpp>
#include <rmcs_msgs/switch.hpp>

namespace rmcs {

/// TagFireController：把"标签瞄准"变成"自动开火"。
///
/// 行为：
///   1. 摩擦轮请求只由跟踪意图决定：intent -> /gimbal/friction_request = true，
///      摩擦轮软启动（FrictionWheelController 负责斜坡）；锁定后可直接拨弹，不用等起转。
///      requires_track_intent=false 时 intent 恒真：上电摩擦轮常转（全自动演示模式）。
///   2. 标签锁定 + 枪管静止（yaw/pitch 角速度低于阈值）+ 瞄准误差小，持续 stable_time ->
///      /auto_aim/should_shoot = true；BulletFeederController17mm 在摩擦轮就绪后拨弹
///      （单发/连发由 bullet_feeder_controller 的 single_shot_default 决定）。
///   3. 标签丢失时 should_shoot 立即变 false，摩擦轮不受影响（仍由 intent 控制）。
///
/// 参数：
///   yaw_velocity_threshold        枪管 yaw 角速度阈值（rad/s），默认 0.20
///   pitch_velocity_threshold      枪管 pitch 角速度阈值（rad/s），默认 0.15
///   yaw_error_threshold_deg       允许开火的最大 yaw 误差（度），默认 2.0
///   pitch_error_threshold_deg     允许开火的最大 pitch 误差（度），默认 2.0
///   stable_time                   需要稳定持续的时间（秒），默认 0.15
///   require_stable                是否要求"枪管静止"判定；false = 识别到就开火（默认 true）
///   requires_track_intent         是否要求跟踪意图（false = 见靶即打的全自动模式），默认 true
class TagFireController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    TagFireController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {

        yaw_velocity_threshold_ = get_parameter_or("yaw_velocity_threshold", 0.20);
        pitch_velocity_threshold_ = get_parameter_or("pitch_velocity_threshold", 0.15);
        yaw_error_threshold_ = get_parameter_or("yaw_error_threshold_deg", 2.0)
                             * std::numbers::pi / 180.0;
        pitch_error_threshold_ = get_parameter_or("pitch_error_threshold_deg", 2.0)
                               * std::numbers::pi / 180.0;
        stable_ticks_ =
            std::max(1, static_cast<int>(std::llround(get_parameter_or("stable_time", 0.15) * 1000.0)));
        requires_track_intent_ = get_parameter_or("requires_track_intent", true);
        require_stable_ = get_parameter_or("require_stable", true);

        // 标签瞄准状态
        register_input("/tag_aim/should_control", tag_aim_should_control_, false);

        // 枪管"是否静止"：IMU 角速度 + 瞄准误差
        register_input("/gimbal/yaw/velocity_imu", yaw_velocity_);
        register_input("/gimbal/pitch/velocity_imu", pitch_velocity_);
        register_input("/gimbal/yaw/control_angle_error", yaw_error_);
        register_input("/gimbal/pitch/control_angle_error", pitch_error_);

        // 摩擦轮状态不在这里读：BulletFeederController17mm 自己会用 /gimbal/friction_ready
        // 拦截拨弹，所以 tag_fire 只输出请求和开火放行，避免与摩擦轮控制器形成循环依赖。
        register_input("/remote/mouse", mouse_, false);
        register_input("/remote/switch/right", switch_right_, false);

        register_output("/gimbal/friction_request", friction_request_, false);
        register_output("/auto_aim/should_shoot", should_shoot_, false);
    }

    void before_updating() override {
        if (!tag_aim_should_control_.ready())
            tag_aim_should_control_.make_and_bind_directly(false);
    }

    void update() override {
        const bool locked = *tag_aim_should_control_;

        const bool track_intent =
            (mouse_.ready() && mouse_->right) || (switch_right_.ready() && *switch_right_ == rmcs_msgs::Switch::UP);
        const bool intent_ok = !requires_track_intent_ || track_intent;

        // 枪管静止判定：角速度足够小 + 瞄准误差足够小
        const bool barrel_still = locked && std::isfinite(*yaw_velocity_)
                               && std::isfinite(*pitch_velocity_) && std::isfinite(*yaw_error_)
                               && std::isfinite(*pitch_error_)
                               && std::abs(*yaw_velocity_) < yaw_velocity_threshold_
                               && std::abs(*pitch_velocity_) < pitch_velocity_threshold_
                               && std::abs(*yaw_error_) < yaw_error_threshold_
                               && std::abs(*pitch_error_) < pitch_error_threshold_;

        if (barrel_still)
            stable_counter_ = std::min(stable_counter_ + 1, stable_ticks_);
        else
            stable_counter_ = 0;

        // 摩擦轮请求只由跟踪意图决定：一按住跟踪就提前起转（软启动 1s），
        // 锁定后摩擦轮已就绪，拨弹可以立即开始，不用再等起转。
        *friction_request_ = intent_ok;

        const bool stable = !require_stable_ || stable_counter_ >= stable_ticks_;
        *should_shoot_ = intent_ok && locked && stable;
    }

private:
    double yaw_velocity_threshold_;
    double pitch_velocity_threshold_;
    double yaw_error_threshold_;
    double pitch_error_threshold_;
    int stable_ticks_ = 150;
    bool requires_track_intent_ = true;
    bool require_stable_ = true;

    InputInterface<bool> tag_aim_should_control_;

    InputInterface<double> yaw_velocity_;
    InputInterface<double> pitch_velocity_;
    InputInterface<double> yaw_error_;
    InputInterface<double> pitch_error_;

    InputInterface<rmcs_msgs::Mouse> mouse_;
    InputInterface<rmcs_msgs::Switch> switch_right_;

    OutputInterface<bool> friction_request_;
    OutputInterface<bool> should_shoot_;

    int stable_counter_ = 0;
};

} // namespace rmcs

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs::TagFireController, rmcs_executor::Component)
