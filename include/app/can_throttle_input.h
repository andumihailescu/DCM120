#pragma once

#include <stdint.h>

#include "config/dcm120_config.h"

class CanThrottleInput
{
public:
    static constexpr uint8_t Center = 128u;

    static constexpr uint16_t pulseForByteUs(uint8_t demand)
    {
        using DCM120Config::RcPwm::MaximumPulseUs;
        using DCM120Config::RcPwm::MinimumPulseUs;
        using DCM120Config::RcPwm::NeutralPulseUs;
        if (demand <= Center)
        {
            const uint32_t span = NeutralPulseUs - MinimumPulseUs;
            return static_cast<uint16_t>(MinimumPulseUs + (span * demand + Center / 2u) / Center);
        }
        constexpr uint32_t UpperByteSpan = UINT8_MAX - Center;
        const uint32_t span = MaximumPulseUs - NeutralPulseUs;
        return static_cast<uint16_t>(NeutralPulseUs +
            (span * (demand - Center) + UpperByteSpan / 2u) / UpperByteSpan);
    }

    void receive(uint8_t demand, uint64_t nowUs)
    {
        expire(nowUs);
        if (demand == Center)
        {
            armed = true;
        }
        if (armed)
        {
            lastReceivedUs = nowUs;
            requestedPulseUs = pulseForByteUs(demand);
        }
    }

    uint16_t pulseUs(uint64_t nowUs)
    {
        expire(nowUs);
        // A late center and demand can be drained in the same CAN batch.
        // The next output update must still observe the timeout as Neutral.
        if (neutralRequired)
        {
            neutralRequired = false;
            return DCM120Config::RcPwm::NeutralPulseUs;
        }
        return armed ? requestedPulseUs : DCM120Config::RcPwm::NeutralPulseUs;
    }

private:
    void expire(uint64_t nowUs)
    {
        if (armed && nowUs - lastReceivedUs >= DCM120Config::Can::ThrottleTimeoutUs)
        {
            armed = false;
            neutralRequired = true;
        }
    }

    uint64_t lastReceivedUs = 0u;
    uint16_t requestedPulseUs = DCM120Config::RcPwm::NeutralPulseUs;
    bool armed = false;
    bool neutralRequired = false;
};
