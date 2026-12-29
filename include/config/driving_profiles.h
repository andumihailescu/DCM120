#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace DCM120Config::DrivingProfiles
{
    inline constexpr std::uint8_t Comfort = 1u;
    inline constexpr std::uint8_t EngineBrakePercent = 0u;

    struct Calibration
    {
        std::array<std::uint8_t, 5u> outputPercent;
        std::uint8_t maximumPercent;
        std::uint16_t riseTimeMs;
    };

    // Knots at 0, 25, 50, 75 and 100 percent trigger travel.
    // Rise time is measured from neutral to the profile ceiling.
    inline constexpr std::array<Calibration, 4u> Calibrations{{
        {{0u, 8u, 24u, 53u, 100u}, 50u, 500u},   // Eco
        {{0u, 10u, 28u, 57u, 100u}, 100u, 500u}, // Comfort
        {{0u, 25u, 50u, 75u, 100u}, 100u, 300u}, // Sport
        {{0u, 46u, 75u, 94u, 100u}, 100u, 200u}  // Sport Plus
    }};

    constexpr bool validCalibrations()
    {
        for (const auto &profile : Calibrations)
        {
            if ((profile.outputPercent.front() != 0u) ||
                (profile.outputPercent.back() != 100u) ||
                (profile.maximumPercent > 100u) || (profile.riseTimeMs == 0u))
            {
                return false;
            }
            for (std::size_t i = 1u; i < profile.outputPercent.size(); ++i)
            {
                if (profile.outputPercent[i] < profile.outputPercent[i - 1u])
                {
                    return false;
                }
            }
        }
        return EngineBrakePercent <= 100u;
    }

    static_assert(validCalibrations());
}
