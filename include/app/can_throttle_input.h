#pragma once

#include <stdint.h>

#include "config/dcm120_config.h"

class CanThrottleInput
{
public:
    static constexpr uint16_t pulseForDemandUs(uint8_t throttle, uint8_t brake)
    {
        using DCM120Config::RcPwm::MaximumPulseUs;
        using DCM120Config::RcPwm::MinimumPulseUs;
        using DCM120Config::RcPwm::NeutralPulseUs;
        constexpr uint32_t FullDemand = 255u;
        if (brake != 0u)
        {
            const uint32_t span = NeutralPulseUs - MinimumPulseUs;
            return static_cast<uint16_t>(
                NeutralPulseUs - (span * brake + FullDemand / 2u) / FullDemand);
        }
        const uint32_t span = MaximumPulseUs - NeutralPulseUs;
        return static_cast<uint16_t>(NeutralPulseUs +
            (span * throttle + FullDemand / 2u) / FullDemand);
    }

    void receive(uint8_t throttle, uint8_t brake, uint64_t nowUs)
    {
        if ((throttle != 0u) && (brake != 0u))
        {
            return;
        }
        expire(nowUs);
        if ((throttle == 0u) && (brake == 0u))
        {
            armed = true;
        }
        if (armed)
        {
            lastReceivedUs = nowUs;
            requestedPulseUs = pulseForDemandUs(throttle, brake);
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
