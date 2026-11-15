#pragma once

#include <stdint.h>

#include "hardware/gpio.h"
#include "drivers/pwm_sample.h"

class PwmInput
{
public:
    using Sample = PwmSample;

    PwmInput() = default;

    bool init(uint pin, uint16_t minimumPulseUs, uint16_t maximumPulseUs);

    Sample sample(uint32_t timeoutUs);

private:
    static void gpioIrqCallback(uint gpio, uint32_t events);
    void onEdge(uint32_t events);

    static PwmInput *activeInstance;

    uint pin = 0;
    uint16_t minimumPulseUs = 0;
    uint16_t maximumPulseUs = 0;

    volatile uint32_t riseTimeUs = 0;
    volatile uint32_t lastUpdateUs = 0;
    volatile uint16_t pulseUs = 0;
    volatile bool waitingForFall = false;
    volatile bool valid = false;
};
