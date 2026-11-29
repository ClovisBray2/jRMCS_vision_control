#pragma once

#include <cstdint>

namespace rmcs_msgs {

enum class ShootCondiction : uint8_t {
    //摩擦轮还没到目标转速，等着，别拨弹
    FRICTION_WAITING = 0,
    //预压：把弹先顶到位、待发
    PRELOADING = 1,
    //正式发射（拨弹盘转、把弹送进摩擦轮）
    SHOOT = 2,
    //卡弹（堵转检测到了）
    JAM = 3,
    //这一发已经打出去了
    FIRED = 4,
};
}
