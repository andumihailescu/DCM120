#pragma once

#include <stdint.h>

#include "hardware/pwm.h"
#include "drivers/esc_direction_signal.h"

class EscOutput
{
public:
    EscOutput() = default;

    bool init(uint pin, uint16_t minimumPulseUs, uint16_t neutralPulseUs, uint16_t maximumPulseUs, uint32_t framePeriodUs);

    void setPulseUs(uint16_t pulseUs);
    void setNeutral();

private:
    uint slice = 0;
    uint channel = 0;
    uint16_t minimumPulseUs = 0;
    uint16_t neutralPulseUs = 0;
    uint16_t maximumPulseUs = 0;
    uint32_t systemClockHz = 0;
    uint32_t dividerTimes16 = 0;
    bool initialized = false;
};

class EscDirectionOutput
{
public:
    EscDirectionOutput() = default;

    bool init(uint pin, uint32_t framePeriodUs, MotorDirection initialDirection = EscDirectionSignal::InitialDirection);

    void setDirection(MotorDirection direction);
    MotorDirection direction() const;

private:
    EscOutput pwmOutput;
    MotorDirection currentDirection =
        EscDirectionSignal::InitialDirection;
    bool initialized = false;
};
