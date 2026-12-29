#pragma once

#include <stdint.h>

#include "config/dcm120_config.h"
#include "app/profiled_throttle_output.h"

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

    bool receive(uint8_t throttle, uint8_t brake, uint64_t nowUs,
                 uint8_t profile = DCM120Config::DrivingProfiles::Comfort)
    {
        if (((throttle != 0u) && (brake != 0u)) ||
            (profile >= DCM120Config::DrivingProfiles::Calibrations.size()))
        {
            return false;
        }
        expire(nowUs);
        if ((throttle == 0u) && (brake == 0u))
        {
            armed = true;
        }
        if (armed)
        {
            if ((brake != 0u) || ((throttleDemand == 0u) && (throttle != 0u)))
            {
                profiledOutput.reset();
            }
            lastReceivedUs = nowUs;
            requestedPulseUs = pulseForDemandUs(throttle, brake);
            throttleDemand = throttle;
            brakeDemand = brake;
            selectedProfile = profile;
        }
        return true;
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

    uint16_t profiledPulseUs(uint64_t nowUs, bool driveEnabled, bool modeMatches)
    {
        expire(nowUs);
        const bool enabled = armed && driveEnabled && !neutralRequired;
        neutralRequired = false;
        if (!modeMatches)
        {
            profiledOutput.reset();
        }
        const uint8_t effectiveThrottle = modeMatches ? throttleDemand : uint8_t{0u};
        return profiledOutput.update(selectedProfile, effectiveThrottle, brakeDemand, enabled, nowUs);
    }

    void observePositiveOutput()
    {
        profiledOutput.observePositiveOutput();
    }

    void clearProfileOutput()
    {
        profiledOutput.reset();
    }

private:
    void expire(uint64_t nowUs)
    {
        if (armed && nowUs - lastReceivedUs >= DCM120Config::Can::ThrottleTimeoutUs)
        {
            armed = false;
            neutralRequired = true;
            profiledOutput.reset();
        }
    }

    uint64_t lastReceivedUs = 0u;
    uint16_t requestedPulseUs = DCM120Config::RcPwm::NeutralPulseUs;
    ProfiledThrottleOutput profiledOutput{};
    uint8_t selectedProfile = DCM120Config::DrivingProfiles::Comfort;
    uint8_t throttleDemand = 0u;
    uint8_t brakeDemand = 0u;
    bool armed = false;
    bool neutralRequired = false;
};
