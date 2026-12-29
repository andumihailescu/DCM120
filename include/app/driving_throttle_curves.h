#pragma once

#include "config/driving_profiles.h"

namespace DrivingThrottleCurves
{
    using Table = std::array<std::uint8_t, 256u>;

    constexpr Table makeTable(const DCM120Config::DrivingProfiles::Calibration &profile)
    {
        std::array<double, 4u> secants{};
        for (std::size_t i = 0u; i < secants.size(); ++i)
        {
            secants[i] = static_cast<double>(profile.outputPercent[i + 1u]) -
                static_cast<double>(profile.outputPercent[i]);
        }
        std::array<double, 5u> slopes{};
        slopes.front() = secants.front();
        slopes.back() = secants.back();
        for (std::size_t i = 1u; i < secants.size(); ++i)
        {
            // Harmonic mean of neighboring slopes for equally spaced knots.
            if ((secants[i - 1u] > 0.0) && (secants[i] > 0.0))
            {
                slopes[i] = 2.0 * secants[i - 1u] * secants[i] /
                    (secants[i - 1u] + secants[i]);
            }
        }
        Table table{};
        for (std::size_t code = 0u; code < table.size() - 1u; ++code)
        {
            const std::size_t interval = (code * 4u) / 255u;
            const double t = static_cast<double>(code * 4u - interval * 255u) / 255.0;
            const double t2 = t * t;
            const double t3 = t2 * t;
            const double percent =
                (2.0 * t3 - 3.0 * t2 + 1.0) * profile.outputPercent[interval] +
                (t3 - 2.0 * t2 + t) * slopes[interval] +
                (-2.0 * t3 + 3.0 * t2) * profile.outputPercent[interval + 1u] +
                (t3 - t2) * slopes[interval + 1u];
            table[code] = static_cast<std::uint8_t>(percent * 255.0 / 100.0 + 0.5);
        }
        table.back() = 255u;
        return table;
    }

    constexpr auto makeTables()
    {
        using DCM120Config::DrivingProfiles::Calibrations;
        std::array<Table, Calibrations.size()> tables{};
        for (std::size_t i = 0u; i < tables.size(); ++i)
        {
            tables[i] = makeTable(Calibrations[i]);
        }
        return tables;
    }

    inline constexpr auto Tables = makeTables();

    constexpr bool validTables()
    {
        for (const auto &table : Tables)
        {
            if ((table.front() != 0u) || (table.back() != 255u))
            {
                return false;
            }
            for (std::size_t code = 1u; code < table.size(); ++code)
            {
                if (table[code] < table[code - 1u])
                {
                    return false;
                }
            }
        }
        return true;
    }

    static_assert(validTables());
}
