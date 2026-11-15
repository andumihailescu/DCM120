#include "app/can_commands.h"

#include <stddef.h>
#include <stdint.h>

#include "app/can_protocol.h"
#include "app/app.h"
#include "mcp2515/can.h"

namespace
{
    constexpr uint8_t CommandPrefixLength = 1u;

    bool handleSoftwareVersion(const can_frame &frame, App &app)
    {
        constexpr uint8_t requestDlc = CommandPrefixLength + DCMProtocol::SoftwareVersionRequestPayloadLength;
        if (frame.can_dlc != requestDlc)
        {
            return false;
        }

        return app.sendSoftwareVersionResponse();
    }

    bool handleSetVehicleState(const can_frame &frame, App &app)
    {
        constexpr uint8_t vehicleStateDlc = CommandPrefixLength + DCMProtocol::VehicleStatePayloadLength;

        if (frame.can_dlc != vehicleStateDlc)
        {
            return false;
        }

        // Protocol field indices are relative to the payload, after command ID.
        constexpr size_t driveModeIndex = CommandPrefixLength + static_cast<size_t>(DCMProtocol::VehicleStateField::DriveMode);
        app.setDriveMode(DCMProtocol::decodeDriveMode(frame.data[driveModeIndex]));
        return true;
    }

    bool handleSetPwmTelemetry(const can_frame &frame, App &app)
    {
        if (frame.can_dlc != DCMProtocol::PwmTelemetryRequestDlc ||
            frame.data[1] > 1u)
        {
            return false;
        }

        app.setPwmTelemetryEnabled(frame.data[1] == 1u);
        return true;
    }

    bool handleEscPowerButton(
        const can_frame &frame, App &app, EscPowerButtonAction action)
    {
        if (frame.can_dlc != DCMProtocol::EscPowerButtonRequestDlc)
        {
            return false;
        }
        return app.requestEscPowerButton(action);
    }
}

namespace DCMCommandDispatcher
{
    bool dispatch(const can_frame &frame, App &app)
    {
        // The full ID comparison rejects extended, RTR and error aliases.
        // Validate the shared frame envelope before reading the command byte.
        if (frame.can_id != DCMProtocol::CommandCanId ||
            frame.can_dlc < CommandPrefixLength ||
            frame.can_dlc > CAN_MAX_DLEN)
        {
            return false;
        }

        switch (static_cast<DCMProtocol::CommandId>(frame.data[0]))
        {
        case DCMProtocol::CommandId::SoftwareVersion:
            return handleSoftwareVersion(frame, app);
        case DCMProtocol::CommandId::SetVehicleState:
            return handleSetVehicleState(frame, app);
        case DCMProtocol::CommandId::SetPwmTelemetry:
            return handleSetPwmTelemetry(frame, app);
        case DCMProtocol::CommandId::StartEsc:
            return handleEscPowerButton(frame, app, EscPowerButtonAction::Start);
        case DCMProtocol::CommandId::StopEsc:
            return handleEscPowerButton(frame, app, EscPowerButtonAction::Stop);
        default:
            return false;
        }
    }
}
