#include <cmath>
#include <string>

#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_core::controller::pid {

// 摩擦前馈：按速度指令的方向输出一个恒定力矩，帮助关节跨过静摩擦门槛。
// 只做前馈，不参与反馈；指令速度进入死区后输出 0，避免静止时来回切换。
//
// 参数：
//   input      输入信号（速度指令，rad/s）
//   output     输出信号（前馈力矩，N·m）
//   deadband        死区（rad/s），|v| 小于该值时不输出
//   torque          默认前馈力矩大小（N·m，正负对称，兼容旧配置）
//   torque_positive 正速度（pitch 向下）时的前馈力矩，默认 = torque
//   torque_negative 负速度（pitch 向上）时的前馈力矩，默认 = torque
//   bias            常值力矩偏置（N·m，正 = 向下），用于抵消重力上仰力矩
//   smoothing       一阶平滑系数（每周期），1.0 表示不平滑
class FrictionFeedforward
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    FrictionFeedforward()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        deadband_ = get_parameter_or("deadband", 0.02);
        torque_ = get_parameter_or("torque", 0.25);
        torque_positive_ = get_parameter_or("torque_positive", torque_);
        torque_negative_ = get_parameter_or("torque_negative", torque_);
        bias_ = get_parameter_or("bias", 0.0);
        smoothing_ = get_parameter_or("smoothing", 0.1);

        register_input(get_parameter("input").as_string(), velocity_);
        register_output(get_parameter("output").as_string(), feedforward_, 0.0);
    }

    void update() override {
        const double v = *velocity_;
        double target = 0.0;
        if (std::isfinite(v)) {
            // 常值重力补偿：始终朝正方向（pitch 向下）补一个力矩。
            target = bias_;
            if (std::abs(v) > deadband_)
                target += v > 0.0 ? torque_positive_ : -torque_negative_;
        }

        // 一阶平滑，避免力矩指令阶跃激励机械结构。
        *feedforward_ += smoothing_ * (target - *feedforward_);
    }

private:
    InputInterface<double> velocity_;
    OutputInterface<double> feedforward_;
    double deadband_ = 0.02;
    double torque_ = 0.25;
    double torque_positive_ = 0.25;
    double torque_negative_ = 0.25;
    double bias_ = 0.0;
    double smoothing_ = 0.1;
};

} // namespace rmcs_core::controller::pid

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_core::controller::pid::FrictionFeedforward, rmcs_executor::Component)
