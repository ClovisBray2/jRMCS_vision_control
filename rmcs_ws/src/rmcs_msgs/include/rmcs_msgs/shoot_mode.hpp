#pragma once

#include <cstdint>

namespace rmcs_msgs {

enum class ShootMode : uint8_t {
    // Fires one projectile each time the mouse is clicked.
    //点一下打一发 单击左键
    SINGLE = 0,

    // Continuously fires projectiles while the mouse is held down.
    //按住连续打 按住左键
    AUTOMATIC = 1,

    // Fires one projectile each time the mouse is clicked, with improved accuracy at the cost of
    // increased firing delay.
    //点一下打一发， 打得更准但延迟更大 单击 + 右键瞄准
    PRECISE = 2,

    // Fires one projectile each time the mouse is clicked, with reduced input delay for faster
    // response, may cause unintended emissions.
    //点一下打一发， 延迟更低但可能多打 快速连点场景
    LOW_LATENCY = 3,

    // Continuously fires projectiles while the mouse is held down, ignoring heat limits but causing
    // health loss.
    //按住狂打， 无视热量上限，代价是掉血 拼命模式
    OVERDRIVE = 4,
};

}