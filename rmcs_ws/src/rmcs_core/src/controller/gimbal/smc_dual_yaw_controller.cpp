#include <algorithm>
#include <cmath>
#include <limits>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

#include "controller/pid/pid_calculator.hpp"
#include "filter/angle_warper.hpp"

namespace rmcs_core::controller::gimbal {

// SMC-based dual yaw controller for the dual-infantry gimbal (top yaw: PID,
// bottom yaw: sliding mode control). The target errors / velocities come from
// DualYawSolver. The legacy brake-based DualYawController is kept separately
// for the hero robot.
class SmcDualYawController
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    SmcDualYawController()
        : rclcpp::Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {

        auto set_pid_parameter = [this](pid::PidCalculator& pid, const std::string& name) {
            pid.kp = get_parameter(name + "_kp").as_double();
            pid.ki = get_parameter(name + "_ki").as_double();
            pid.kd = get_parameter(name + "_kd").as_double();
            get_parameter(name + "_integral_min", pid.integral_min);
            get_parameter(name + "_integral_max", pid.integral_max);
            get_parameter(name + "_output_min", pid.output_min);
            get_parameter(name + "_output_max", pid.output_max);
        };
        set_pid_parameter(top_yaw_angle_pid_, "top_yaw_angle");
        set_pid_parameter(top_yaw_velocity_pid_, "top_yaw_velocity");

        // GM6020 的速度反馈是 1 rpm 量化的；速度环 kp 提高后会把每个台阶放大成
        // 约 0.1 N·m 的力矩跳变，听起来是高频嗡嗡声。进速度环前先做一阶低通。
        top_yaw_velocity_filter_alpha_ =
            get_parameter_or("top_yaw_velocity_filter_alpha", 0.2);

        get_parameter("bottom_yaw_smc_c", smc_c_);
        get_parameter("bottom_yaw_smc_k", smc_k_);
        get_parameter("bottom_yaw_smc_epsilon", smc_epsilon_);
        get_parameter("bottom_yaw_smc_phi", smc_phi_);
        get_parameter("bottom_yaw_inertia", smc_j_);
        get_parameter("bottom_yaw_max_torque", max_torque_);
        get_parameter("bottom_yaw_accel_ff_alpha", accel_ff_alpha_);
        top_yaw_angle_limit_ = get_parameter_or("top_yaw_angle_limit", 0.9);

        register_input("/gimbal/top_yaw/target_angle_error", top_yaw_target_error_);
        register_input("/gimbal/bottom_yaw/target_angle_error", bottom_yaw_target_error_);

        register_input("/gimbal/top_yaw/target_angle_velocity", top_yaw_target_velocity_);
        register_input("/gimbal/bottom_yaw/target_angle_velocity", bottom_yaw_target_velocity_);

        // top yaw 速度环必须用 top 关节自己的速度。原来用 /gimbal/yaw/velocity_imu
        // （整个云台的世界 yaw 角速度）：bottom 一转，世界速度就大于 top 的期望速度，
        // 误差变负，top 反而刹车，几乎不参与转动（实测慢转 +17° 时 top 只动 0.4°）。
        register_input("/gimbal/top_yaw/velocity", top_yaw_velocity_);
        register_input("/gimbal/bottom_yaw/estimated_velocity", estimated_bottom_yaw_velocity_);

        register_output("/gimbal/top_yaw/control_torque", top_yaw_control_torque_, 0.0);
        register_output("/gimbal/bottom_yaw/control_torque", bottom_yaw_control_torque_, 0.0);

        register_output("/debug/sliding_value", sliding_value_, nan_);
    }

    void update() override {
        if (std::isnan(*top_yaw_target_error_) || std::isnan(*bottom_yaw_target_error_)
            || std::isnan(*top_yaw_target_velocity_) || std::isnan(*bottom_yaw_target_velocity_)
            || std::isnan(*estimated_bottom_yaw_velocity_)) {
            *top_yaw_control_torque_ = nan_;
            *bottom_yaw_control_torque_ = nan_;
            return;
        }

        // Both errors exceeding the limit means the gimbal is still far away and the top joint is
        // about to run out of travel: drop the integrators so the recovery does not overshoot.
        if (std::abs(*bottom_yaw_target_error_) > top_yaw_angle_limit_
            || std::abs(*top_yaw_target_error_) > top_yaw_angle_limit_) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 1000,
                "Top yaw angle is near limit, resetting PID.");
            top_yaw_angle_pid_.clear_integral();
            top_yaw_velocity_pid_.clear_integral();
        }

        if (*top_yaw_target_error_ * top_yaw_angle_pid_.integral() < 0) {
            // If the error sign changes, reset the PID to prevent overshoot
            top_yaw_angle_pid_.clear_integral();
            top_yaw_velocity_pid_.clear_integral();
        }

        double desired_top_vel =
            top_yaw_angle_pid_.update(filter::wrap_to_pi(*top_yaw_target_error_))
            + *top_yaw_target_velocity_;
        // 反馈用 top 关节速度（与 desired_top_vel 同一坐标系）。
        // 注意：top_yaw_target_velocity_ 来自 control_angle_velocity，当前该输入
        // 不存在时被置 0，所以这里等价于纯角度环输出。
        // 先一阶低通：alpha=0.2 @1kHz 约 31Hz 截止，削掉 1 rpm 量化台阶。
        top_yaw_velocity_filtered_ +=
            top_yaw_velocity_filter_alpha_ * (*top_yaw_velocity_ - top_yaw_velocity_filtered_);
        *top_yaw_control_torque_ =
            top_yaw_velocity_pid_.update(desired_top_vel - top_yaw_velocity_filtered_);

        double e = filter::wrap_to_pi(*bottom_yaw_target_error_);
        double de = *bottom_yaw_target_velocity_ - *estimated_bottom_yaw_velocity_;

        double s = smc_c_ * e + de;
        double sat_s = std::clamp(s / smc_phi_, -1.0, 1.0);

        double raw_accel_ff = (*bottom_yaw_target_velocity_ - prev_bottom_target_vel_) / dt_;
        prev_bottom_target_vel_ = *bottom_yaw_target_velocity_;

        accel_ff_filtered_ =
            accel_ff_alpha_ * raw_accel_ff + (1.0 - accel_ff_alpha_) * accel_ff_filtered_;

        double tau =
            smc_j_ * (smc_c_ * de + smc_k_ * s + smc_epsilon_ * sat_s + accel_ff_filtered_);

        *bottom_yaw_control_torque_ = std::clamp(tau, -max_torque_, max_torque_);

        *sliding_value_ = s;
    }

private:
    static constexpr double nan_ = std::numeric_limits<double>::quiet_NaN();
    static constexpr double dt_ = 0.001;

    pid::PidCalculator top_yaw_angle_pid_, top_yaw_velocity_pid_;

    double smc_c_ = 10.0;
    double smc_k_ = 5.0;
    double smc_epsilon_ = 1.0;
    double smc_phi_ = 0.1;
    double smc_j_ = 0.05;
    double max_torque_ = 3.0;

    double accel_ff_alpha_ = 0.3;
    double accel_ff_filtered_ = 0.0;
    double prev_bottom_target_vel_ = 0.0;

    double top_yaw_angle_limit_ = 0.9;

    // 一阶低通：削掉 GM6020 1 rpm 量化速度引起的力矩台阶
    double top_yaw_velocity_filter_alpha_ = 0.2;
    double top_yaw_velocity_filtered_ = 0.0;

    InputInterface<double> top_yaw_target_error_, bottom_yaw_target_error_;
    InputInterface<double> top_yaw_target_velocity_, bottom_yaw_target_velocity_;
    InputInterface<double> estimated_bottom_yaw_velocity_;
    InputInterface<double> top_yaw_velocity_;

    OutputInterface<double> top_yaw_control_torque_, bottom_yaw_control_torque_;

    OutputInterface<double> sliding_value_;
};

} // namespace rmcs_core::controller::gimbal

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::gimbal::SmcDualYawController, rmcs_executor::Component)
