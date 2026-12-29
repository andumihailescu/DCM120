#pragma once

#include <algorithm>

#include "app/driving_throttle_curves.h"
#include "config/dcm120_config.h"

class ProfiledThrottleOutput
{
public:
    std::uint16_t update(std::uint8_t profile, std::uint8_t throttle,
                         std::uint8_t brake, bool enabled, std::uint64_t nowUs)
    {
        using namespace DCM120Config::RcPwm;
        if (!enabled)
        {
            reset();
            return NeutralPulseUs;
        }

        if (brake != 0u)
        {
            reset();
            return brakePulse(brake, 255u);
        }

        if (throttle == 0u)
        {
            rising = false;
            throttleScaled = 0u;
            return releaseArmed ? brakePulse(DCM120Config::DrivingProfiles::EngineBrakePercent, 100u)
                                : NeutralPulseUs;
        }

        const auto &calibration = DCM120Config::DrivingProfiles::Calibrations[profile];
        constexpr std::uint32_t Span = MaximumPulseUs - NeutralPulseUs;
        const std::uint32_t ceilingUs = Span * calibration.maximumPercent / 100u;
        const std::uint32_t requestedUs =
            (Span * DrivingThrottleCurves::Tables[profile][throttle] + 127u) / 255u;
        const std::uint64_t target = std::min(requestedUs, ceilingUs) * Scale;
        if (rising)
        {
            const auto elapsedUs = std::min<std::uint64_t>(
                nowUs - lastUpdateUs, DCM120Config::Can::ThrottleTimeoutUs);
            const std::uint64_t risePerSecond = ceilingUs * 1000u / calibration.riseTimeMs;
            throttleScaled = std::min(target, throttleScaled + elapsedUs * risePerSecond);
        }
        rising = true;
        lastUpdateUs = nowUs;
        return static_cast<std::uint16_t>(NeutralPulseUs + throttleScaled / Scale);
    }

    void observePositiveOutput()
    {
        releaseArmed = true;
    }

    void reset()
    {
        throttleScaled = 0u;
        rising = false;
        releaseArmed = false;
    }

private:
    static constexpr std::uint64_t Scale = 1'000'000u;

    static constexpr std::uint16_t brakePulse(std::uint32_t amount, std::uint32_t fullScale)
    {
        using namespace DCM120Config::RcPwm;
        const std::uint32_t span = NeutralPulseUs - MinimumPulseUs;
        return static_cast<std::uint16_t>(NeutralPulseUs -
            (span * amount + fullScale / 2u) / fullScale);
    }

    std::uint64_t throttleScaled = 0u;
    std::uint64_t lastUpdateUs = 0u;
    bool rising = false;
    bool releaseArmed = false;
};
