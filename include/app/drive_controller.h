#pragma once

#include <stdint.h>

#include "app/drive_mode.h"
#include "drivers/esc_output.h"

class DriveController
{
public:
    DriveController() = default;

    bool init(uint throttlePin, uint directionPin, uint16_t minimumPulseUs, uint16_t neutralPulseUs, uint16_t maximumPulseUs, uint32_t framePeriodUs, DriveMode initialMode = DriveModePolicy::InitialMode);

    void setMode(DriveMode mode);
    DriveMode mode() const;

    void setThrottleRequestUs(uint16_t requestedPulseUs);
    void setThrottleRequestUs(uint16_t requestedPulseUs, uint32_t nowUs);
    uint16_t throttlePulseUs() const;
    MotorDirection direction() const;
    bool transitionInProgress() const;

private:
    void advanceTransition(uint32_t nowUs);

    EscOutput throttleOutput;
    EscDirectionOutput directionOutput;

    uint16_t minimumPulseUs = 0;
    uint16_t neutralPulseUs = 0;
    uint16_t maximumPulseUs = 0;
    uint16_t lastThrottlePulseUs = 0;
    uint32_t transitionStartedUs = 0;
    uint32_t transitionPhaseDurationUs = 0;
    DriveMode currentMode = DriveModePolicy::InitialMode;
    DriveTransitionPhase transitionPhase = DriveTransitionPhase::None;
    bool initialized = false;
};
