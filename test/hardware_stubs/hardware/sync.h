#pragma once
#include <cstdint>
namespace FakeHardware
{
    inline std::uint32_t interruptState = 0;
}
inline std::uint32_t save_and_disable_interrupts()
{
    const std::uint32_t previous = FakeHardware::interruptState;
    FakeHardware::interruptState = 1;
    return previous;
}
inline void restore_interrupts(std::uint32_t previous)
{
    FakeHardware::interruptState = previous;
}
