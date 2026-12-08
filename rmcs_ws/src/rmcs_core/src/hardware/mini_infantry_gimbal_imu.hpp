#pragma once

#include <chrono>
#include <cstdint>
#include <optional>

#include <rmcs_description/tf_description.hpp>

#include "filter/low_pass_filter.hpp"
#include "hardware/device/bmi088_ekf.hpp"
#include "hardware/device/board_clock_lifter.hpp"

namespace rmcs_core::hardware {

// Upper-board IMU processing shared by the MiniInfantry hardware components.
class MiniInfantryGimbalImu {
public:
    MiniInfantryGimbalImu(std::int16_t bias_x, std::int16_t bias_y, std::int16_t bias_z)
        : bias_x_{bias_x}
        , bias_y_{bias_y}
        , bias_z_{bias_z} {}

    void store_accelerometer(
        std::int16_t x, std::int16_t y, std::int16_t z, std::uint32_t timestamp) {
        imu_.push_accelerometer_sample(x, y, z, clock_.advance_timebase(timestamp));
    }

    void store_gyroscope(
        std::int16_t x, std::int16_t y, std::int16_t z, std::uint32_t timestamp) {
        if (const auto time = clock_.lift_timestamp(timestamp))
            imu_.try_update_with_gyroscope_sample(x - bias_x_, y - bias_y_, z - bias_z_, *time);
    }

    bool update(rmcs_description::Tf& tf, double& yaw_velocity, double& pitch_velocity) {
        const auto snapshot = imu_.snapshot();
        if (!snapshot)
            return false;

        const auto now = std::chrono::steady_clock::now();
        if (snapshot->timestamp != last_timestamp_) {
            if (now - last_update_ >= kTimeout) {
                yaw_filter_.reset();
                pitch_filter_.reset();
            }
            last_timestamp_ = snapshot->timestamp;
            last_update_ = now;
        }
        if (now - last_update_ >= kTimeout)
            return false;

        using namespace rmcs_description;
        tf.set_transform<PitchLink, OdomImu>(snapshot->orientation.conjugate());
        tf.set_transform<BaseLink, RawImu>(snapshot->orientation);
        yaw_velocity = yaw_filter_.update(snapshot->gyro_body.z());
        pitch_velocity = pitch_filter_.update(snapshot->gyro_body.y());
        return true;
    }

private:
    static constexpr auto kTimeout = std::chrono::milliseconds{50};

    const std::int16_t bias_x_, bias_y_, bias_z_;
    device::Bmi088Ekf imu_{device::Bmi088Ekf::Config{}};
    device::BoardClockLifter clock_;
    std::optional<device::Bmi088Ekf::TimePoint> last_timestamp_;
    std::chrono::steady_clock::time_point last_update_{};
    filter::LowPassFilter<> yaw_filter_{8.0, 1000.0};
    filter::LowPassFilter<> pitch_filter_{4.0, 1000.0};
};

} // namespace rmcs_core::hardware
