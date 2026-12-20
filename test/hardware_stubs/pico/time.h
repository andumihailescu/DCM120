#pragma once
#include "hardware/gpio.h"
inline std::uint32_t time_us_32() { return FakeHardware::nowUs; }
inline std::uint64_t time_us_64()
{
    return FakeHardware::useTime64 ? FakeHardware::nowUs64 : FakeHardware::nowUs;
}
