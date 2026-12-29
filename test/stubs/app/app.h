#pragma once

#include <stddef.h>
#include <stdint.h>

#include "app/drive_mode.h"
#include "drivers/esc_power_button_relay.h"

// Records the application's command boundary; no drive/hardware implementation.
class App
{
public:
    void setDriveMode(DriveMode mode)
    {
        currentMode = mode;
        ++setDriveModeCallCount;
    }

    DriveMode driveMode() const
    {
        return currentMode;
    }

    size_t setDriveModeCalls() const
    {
        return setDriveModeCallCount;
    }

    bool requestEscPowerButton(EscPowerButtonAction action)
    {
        lastButtonAction = action;
        ++buttonCalls;
        return buttonResult;
    }
    size_t escButtonCalls() const { return buttonCalls; }
    EscPowerButtonAction escButtonAction() const { return lastButtonAction; }
    void setEscButtonResult(bool result) { buttonResult = result; }

private:
    DriveMode currentMode = DriveModePolicy::InitialMode;
    size_t setDriveModeCallCount = 0;
    size_t buttonCalls = 0;
    bool buttonResult = true;
    EscPowerButtonAction lastButtonAction = EscPowerButtonAction::Start;
};
