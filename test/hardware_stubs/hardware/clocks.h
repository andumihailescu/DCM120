#pragma once
#include <cstdint>
inline constexpr int clk_sys = 0;
inline std::uint32_t clock_get_hz(int) { return 150000000u; }
