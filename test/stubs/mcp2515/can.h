#pragma once

#include <cstdint>

using canid_t = std::uint32_t;

inline constexpr canid_t CAN_EFF_FLAG = 0x80000000UL;
inline constexpr canid_t CAN_RTR_FLAG = 0x40000000UL;
inline constexpr canid_t CAN_ERR_FLAG = 0x20000000UL;
inline constexpr std::uint8_t CAN_MAX_DLEN = 8;

struct can_frame
{
    canid_t can_id = 0;
    std::uint8_t can_dlc = 0;
    std::uint8_t data[CAN_MAX_DLEN]{};
};
