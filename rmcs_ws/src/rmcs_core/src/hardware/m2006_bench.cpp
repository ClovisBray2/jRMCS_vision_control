#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

#include <librmcs/board/c_board.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

#include "controller/pid/pid_calculator.hpp"
#include "hardware/device/can_packet.hpp"
#include "hardware/device/dji_motor.hpp"
#include "hardware/tag_distance_gate.hpp"

namespace rmcs_core::hardware {

class M2006Bench final
    : public rmcs_executor::Component
    , public rclcpp::Node
    , private librmcs::board::CBoard::Callback {
public:
    M2006Bench()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , target_velocity_{number_parameter("m2006.target_speed_rpm") * (2.0 * std::numbers::pi / 60.0)}
        , speed_pid_{controller::pid::make_pid_calculator(
              *this, "m2006.speed_pid.", 0.05, 0.0002, 0.0)}
        , motor_{*this, *this, "/m2006_bench/motor", motor_config()}
        , distance_gate_{*this, get_parameter("distance_status_topic").as_string()} {
        if (!std::isfinite(target_velocity_) || target_velocity_ <= 0.0)
            throw std::invalid_argument("m2006.target_speed_rpm must be finite and positive");

        const double torque_limit = number_parameter("m2006.torque_limit_nm");
        if (!(torque_limit >= 0.0 && torque_limit <= motor_.max_torque()))
            throw std::invalid_argument("m2006.torque_limit_nm is outside the driver torque range");
        if (!std::isfinite(speed_pid_.kp) || !std::isfinite(speed_pid_.ki)
            || !std::isfinite(speed_pid_.kd)
            || !(speed_pid_.integral_min <= speed_pid_.integral_max))
            throw std::invalid_argument("m2006.speed_pid has invalid gains or integral limits");
        speed_pid_.output_min = -torque_limit;
        speed_pid_.output_max = torque_limit;

        const auto serial = get_parameter("m2006.board_serial").as_string();
        if (serial.empty())
            throw std::invalid_argument("m2006.board_serial must identify the bench C board");

        try {
            board_.emplace(static_cast<Callback&>(*this), serial);
        } catch (const std::runtime_error& error) {
            RCLCPP_WARN(
                get_logger(), "M2006 bench offline: %s. Restart after connecting the C board.",
                error.what());
        }
    }

    ~M2006Bench() override {
        if (!board_)
            return;
        try {
            send_torque(0.0);
            // Allow queued USB transfers to complete before closing the link.
            std::this_thread::sleep_for(std::chrono::milliseconds{10});
        } catch (const std::exception& error) {
            RCLCPP_WARN(
                get_logger(), "Could not send the final zero-torque frame: %s", error.what());
        }
    }

    void update() override {
        if (!board_)
            return;

        motor_.update_status();
        if (motor_.alive() && distance_gate_.in_range()) {
            send_torque(speed_pid_.update(target_velocity_ - motor_.velocity()));
        } else {
            speed_pid_.reset();
            send_torque(0.0);
        }
    }

private:
    double number_parameter(const char* name) const {
        const auto value = get_parameter(name);
        return value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER
                 ? static_cast<double>(value.as_int())
                 : value.as_double();
    }

    device::DjiMotor::Config motor_config() const {
        const auto can_id = get_parameter("m2006.can_id").as_int();
        if (can_id < 1 || can_id > 8)
            throw std::invalid_argument("m2006.can_id must be between 1 and 8");
        auto config = device::DjiMotor::Config{
            device::DjiMotor::Type::kM2006, static_cast<std::uint8_t>(can_id)};
        config.set_raw_command_max(10000);
        if (get_parameter("m2006.reversed").as_bool())
            config.set_reversed();
        return config;
    }

    void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
        if (can == Spec::kCans.kCan1 && !data.is_extended_can_id && !data.is_remote_transmission)
            motor_.match_then_store_status(data.can_id, data.can_data);
    }

    void send_torque(double torque) {
        auto packet = device::CanPacket8{0};
        packet.data[(motor_.id() - 1) % 4] = motor_.generate_command(torque).data;
        auto transmission = board_->start_transmit();
        transmission.can_transmit(
            Spec::kCans.kCan1, {.can_id = motor_.send_id(), .can_data = packet.as_bytes()});
    }

    const double target_velocity_;
    controller::pid::PidCalculator speed_pid_;
    device::DjiMotor motor_;
    TagDistanceGate distance_gate_;
    std::optional<librmcs::board::CBoard> board_;
};

} // namespace rmcs_core::hardware

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::M2006Bench, rmcs_executor::Component)
