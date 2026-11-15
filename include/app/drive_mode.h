#pragma once

#include <stdint.h>

#include "drivers/esc_direction_signal.h"

enum class DriveMode : uint8_t
{
    Neutral,
    Forward,
    Reverse,
};

enum class DriveTransitionPhase : uint8_t
{
    None,
    NeutralBeforeDirection,
    DirectionSettling,
};

namespace DriveModePolicy
{
    inline constexpr DriveMode InitialMode = DriveMode::Neutral;

    constexpr DriveMode normalize(DriveMode mode)
    {
        switch (mode)
        {
        case DriveMode::Forward:
        case DriveMode::Reverse:
            return mode;
        case DriveMode::Neutral:
        default:
            return DriveMode::Neutral;
        }
    }

    constexpr uint16_t selectThrottlePulseUs(DriveMode mode, uint16_t requestedPulseUs, uint16_t neutralPulseUs, bool transitionInProgress = false)
    {
        if (normalize(mode) == DriveMode::Neutral)
        {
            return neutralPulseUs;
        }
        else if (transitionInProgress)
        {
            return neutralPulseUs;
        }
        else
        {
            return requestedPulseUs;
        }
    }

    constexpr bool settleElapsed(uint32_t nowUs, uint32_t settleStartedUs, uint32_t settleDurationUs)
    {
        return nowUs - settleStartedUs >= settleDurationUs;
    }

    constexpr DriveTransitionPhase nextTransitionPhase(DriveTransitionPhase phase)
    {
        switch (phase)
        {
        case DriveTransitionPhase::NeutralBeforeDirection:
            return DriveTransitionPhase::DirectionSettling;
        case DriveTransitionPhase::DirectionSettling:
            return DriveTransitionPhase::None;
        case DriveTransitionPhase::None:
        default:
            return DriveTransitionPhase::None;
        }
    }

    constexpr DriveTransitionPhase preserveDirectionSettling(DriveTransitionPhase phase)
    {
        if (phase == DriveTransitionPhase::DirectionSettling)
        {
            return phase;
        }
        else
        {
            return DriveTransitionPhase::None;
        }
    }

    constexpr MotorDirection directionFor(DriveMode mode)
    {
        if (normalize(mode) == DriveMode::Reverse)
        {
            return MotorDirection::Reverse;
        }
        else
        {
            return MotorDirection::Forward;
        }
    }

    static_assert(selectThrottlePulseUs(DriveMode::Neutral, 1000, 1500) == 1500);
    static_assert(selectThrottlePulseUs(DriveMode::Neutral, 2000, 1500) == 1500);
    static_assert(selectThrottlePulseUs(DriveMode::Forward, 2000, 1500, true) == 1500);
    static_assert(settleElapsed(20100, 100, 20000));
    static_assert(!settleElapsed(20099, 100, 20000));
    static_assert(settleElapsed(0x00000010u, 0xFFFFFFF0u, 32u));
    static_assert(nextTransitionPhase(DriveTransitionPhase::NeutralBeforeDirection) == DriveTransitionPhase::DirectionSettling);
    static_assert(nextTransitionPhase(DriveTransitionPhase::DirectionSettling) == DriveTransitionPhase::None);
    static_assert(preserveDirectionSettling(DriveTransitionPhase::DirectionSettling) == DriveTransitionPhase::DirectionSettling);
    static_assert(preserveDirectionSettling(DriveTransitionPhase::NeutralBeforeDirection) == DriveTransitionPhase::None);
    static_assert(directionFor(DriveMode::Forward) == MotorDirection::Forward);
    static_assert(directionFor(DriveMode::Neutral) == MotorDirection::Forward);
    static_assert(directionFor(DriveMode::Reverse) == MotorDirection::Reverse);
}
