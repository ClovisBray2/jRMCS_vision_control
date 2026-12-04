#pragma once

#include <cstdint>

namespace rmcs_msgs {

enum class Switch : uint8_t { UNKNOWN = 0, UP = 1, DOWN = 2, MIDDLE = 3 };

constexpr bool remote_control_enabled(Switch left, Switch right) {
    return left != Switch::UNKNOWN && right != Switch::UNKNOWN
        && !(left == Switch::DOWN && right == Switch::DOWN);
}

} // namespace rmcs_msgs
