#pragma once

#include <bit>
#include <cstdint>

namespace rmcs_msgs {

//__attribute__((packed))让结构体或联合体的每个成员，都以最小可能的内存空间来放置
struct __attribute__((packed)) Mouse {
    //出厂设置”工厂
    constexpr static inline Mouse zero() {
        constexpr uint8_t zero = 0;
        return std::bit_cast<Mouse>(zero);
    }

    bool left  : 1;// 位域写法 → 真的只占 1 bit
    bool right : 1;
};

} // namespace rmcs_msgs