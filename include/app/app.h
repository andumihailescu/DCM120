#pragma once

#include <stdint.h>

#include "drivers/can_manager.h"
#include "app/drive_controller.h"
#include "app/can_throttle_input.h"
#include "drivers/esc_power_button_relay.h"
#include "app/command_message_transport.h"
#include "app/uds_diagnostic_server.h"

class App
{
public:
    App();

    bool init();
    void update();
    bool hardResetReady() const;
    void setDriveMode(DriveMode mode);
    DriveMode driveMode() const;
    void setMotorDirection(MotorDirection direction);
    MotorDirection motorDirection() const;
    bool sendSoftwareVersionResponse();
    std::array<uint8_t, 5> softwareVersionBytes() const;
    void setPwmTelemetryEnabled(bool enabled);
    bool requestEscPowerButton(EscPowerButtonAction action);

private:
    bool serviceCan();
    void serviceDiagnostics(bool receiveDrained);
    void serviceCommandTransport();
    void servicePwmTelemetry();
    bool acquireNvmWriteInhibit();
    void releaseNvmWriteInhibitAfterCanDrain();
    void trackSettledNeutral();
    bool hasSettledNeutral();
    NvmStore::WriteResult writePersistentData(NvmStore::Key key, const uint8_t *data, size_t size);

    CanThrottleInput throttleInput;
    DriveController drive;
    CANManager can;
    EscPowerButtonRelay escPowerButton;
    CommandMessageTransport commandTransport;
    UdsDiagnosticServer diagnosticServer;
    bool initialized = false;
    bool nvmWriteInhibited = false;
    bool nvmWriteFinished = false;
    bool neutralTracked = false;
    uint64_t neutralSinceUs = 0u;

    uint32_t lastCanInitAttemptUs = 0;
    bool canReady = false;
    bool pwmTelemetryEnabled = false;
    bool pwmTelemetryAttempted = false;
    uint32_t lastPwmTelemetryAttemptUs = 0;
};
