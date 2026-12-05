#include <algorithm>

#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_core::controller::shooting {

class HeatController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    HeatController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , heat_per_shot(get_parameter("heat_per_shot").as_int())
        , reserved_heat(get_parameter("reserved_heat").as_int())
        , debug_bullet_allowance(get_parameter_or(
              "debug_bullet_allowance", static_cast<std::int64_t>(-1))) {

        register_input("/referee/shooter/cooling", shooter_cooling_);
        register_input("/referee/shooter/heat_limit", shooter_heat_limit_);

        register_input("/gimbal/bullet_fired", bullet_fired_);

        register_output(
            "/gimbal/control_bullet_allowance/limited_by_heat", control_bullet_allowance_, 0);

        // Restored for the referee UI (v2 published `/gimbal/shooter/heat`).
        register_output("/gimbal/shooter/heat", shooter_heat_output_, 0);
    }

    void update() override {
        shooter_heat_ = std::max<int64_t>(0, shooter_heat_ - *shooter_cooling_);

        if (*bullet_fired_)
            shooter_heat_ += heat_per_shot + 10;

        *shooter_heat_output_ = shooter_heat_;
        if (debug_bullet_allowance >= 0) {
            // 调试模式：固定额度，绕过裁判系统热量限制
            *control_bullet_allowance_ = debug_bullet_allowance;
        } else {
            *control_bullet_allowance_ = std::max<int64_t>(
                0, (*shooter_heat_limit_ - shooter_heat_ - reserved_heat) / heat_per_shot);
        }
    }

private:
    InputInterface<int64_t> shooter_cooling_;
    InputInterface<int64_t> shooter_heat_limit_;

    InputInterface<bool> bullet_fired_;

    const int64_t heat_per_shot;
    const int64_t reserved_heat;
    // 调试用：>= 0 时直接作为弹量额度，-1 表示按正常热量公式计算
    const int64_t debug_bullet_allowance;

    int64_t shooter_heat_ = 0;

    OutputInterface<int64_t> control_bullet_allowance_;
    OutputInterface<int64_t> shooter_heat_output_;
};

} // namespace rmcs_core::controller::shooting

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::controller::shooting::HeatController, rmcs_executor::Component)
