#pragma once

#include <stdint.h>

enum class MotorDirection : uint8_t
{
    Reverse,
    Forward,
};

namespace EscDirectionSignal
{
    inline constexpr uint16_t ReversePulseUs = 1000;
    inline constexpr uint16_t ForwardPulseUs = 2000;
    inline constexpr MotorDirection InitialDirection =
        MotorDirection::Forward;

    constexpr uint16_t pulseUs(MotorDirection direction)
    {
        if (direction == MotorDirection::Reverse)
        {
            return ReversePulseUs;
        }
        else
        {
            return ForwardPulseUs;
        }
    }

    static_assert(pulseUs(MotorDirection::Reverse) == 1000);
    static_assert(pulseUs(MotorDirection::Forward) == 2000);
}
