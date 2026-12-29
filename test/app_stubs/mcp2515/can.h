#pragma once
#include "../../stubs/mcp2515/can.h"
inline constexpr canid_t CAN_SFF_MASK = 0x000007FFu;
inline constexpr canid_t CAN_EFF_MASK = 0x1FFFFFFFu;
