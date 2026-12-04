#pragma once

#include <mutex>

#include <librmcs/board/c_board.hpp>

#include "hardware/device/dr16.hpp"

namespace rmcs_core::hardware {

class Dr16BoardCallback : public librmcs::board::CBoard::Callback {
public:
    struct Handset {
        Eigen::Vector2d joystick_left, joystick_right;
        rmcs_msgs::Switch switch_left, switch_right;
    };

    Handset read_handset() {
        const std::lock_guard lock{mutex_};
        dr16_.update_status();
        return {dr16_.joystick_left(), dr16_.joystick_right(), dr16_.switch_left(),
                dr16_.switch_right()};
    }

private:
    void uart_receive_callback(const Spec::Uart& uart, const View::Uart& data) final {
        if (uart == Spec::kUarts.kDbus) {
            const std::lock_guard lock{mutex_};
            dr16_.store_status(data.uart_data.data(), data.uart_data.size());
        }
    }

    std::mutex mutex_;
    device::Dr16 dr16_;
};

} // namespace rmcs_core::hardware
