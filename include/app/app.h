#pragma once

#include <stdint.h>

#include "drivers/can_manager.h"
#include "app/drive_controller.h"
#include "drivers/pwm_input.h"
#include "drivers/esc_power_button_relay.h"

class App
{
public:
    App();

    bool init();
    void update();
    void setDriveMode(DriveMode mode);
    DriveMode driveMode() const;
    void setMotorDirection(MotorDirection direction);
    MotorDirection motorDirection() const;
    bool sendSoftwareVersionResponse();
    void setPwmTelemetryEnabled(bool enabled);
    bool requestEscPowerButton(EscPowerButtonAction action);

private:
    void serviceCan();
    void servicePwmTelemetry();

    PwmInput speedInput;
    DriveController drive;
    CANManager can;
    EscPowerButtonRelay escPowerButton;
    bool initialized = false;

    uint32_t lastCanInitAttemptUs = 0;
    bool canReady = false;
    bool pwmTelemetryEnabled = false;
    bool pwmTelemetryAttempted = false;
    uint32_t lastPwmTelemetryAttemptUs = 0;
};
