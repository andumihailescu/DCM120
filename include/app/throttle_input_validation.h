#pragma once

#include <stdint.h>

#include "drivers/pwm_sample.h"

namespace ThrottleInputValidation
{
    constexpr bool isFresh(const PwmSample &sample, uint32_t nowUs, uint32_t timeoutUs)
    {
        if (!sample.valid)
        {
            return false;
        }
        else if (nowUs - sample.lastUpdateUs > timeoutUs)
        {
            return false;
        }
        else
        {
            return true;
        }
    }

    constexpr uint16_t selectOutputPulse(const PwmSample &sample, uint32_t nowUs, uint32_t timeoutUs, uint16_t neutralPulseUs)
    {
        if (isFresh(sample, nowUs, timeoutUs))
        {
            return sample.pulseUs;
        }
        else
        {
            return neutralPulseUs;
        }
    }

    static_assert(isFresh(PwmSample{1500, 100, true}, 200, 100));
    static_assert(!isFresh(PwmSample{1500, 100, true}, 201, 100));
    static_assert(isFresh(PwmSample{1500, 0xFFFFFFF0u, true}, 0x00000010u, 32u));
    static_assert(!isFresh(PwmSample{1500, 100, false}, 100, 100));
}
