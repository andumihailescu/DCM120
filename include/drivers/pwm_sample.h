#pragma once

#include <stdint.h>

struct PwmSample
{
    uint16_t pulseUs = 0;
    uint32_t lastUpdateUs = 0;
    bool valid = false;
};
