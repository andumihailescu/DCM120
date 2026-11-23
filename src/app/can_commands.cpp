#include "app/can_commands.h"

#include "app/can_protocol.h"
#include "app/app.h"
#include "mcp2515/can.h"

namespace DCMCommandDispatcher
{
    CommandStatus dispatchMessage(const uint8_t *data, uint8_t length, App &app, CommandResponse &response)
    {
        response = {};
        if (data == nullptr || length == 0u || length > 48u)
        {
            return CommandStatus::InvalidRequest;
        }
        switch (static_cast<DCMProtocol::CommandId>(data[0]))
        {
        case DCMProtocol::CommandId::SoftwareVersion:
            if (length != 1u)
            {
                return CommandStatus::InvalidRequest;
            }
            response.data = app.softwareVersionBytes();
            response.length = DCMProtocol::SoftwareVersionResponseDlc;
            return CommandStatus::Accepted;
        case DCMProtocol::CommandId::SetVehicleState:
            if (length != 2u)
            {
                return CommandStatus::InvalidRequest;
            }
            app.setDriveMode(DCMProtocol::decodeDriveMode(data[1]));
            return CommandStatus::Accepted;
        case DCMProtocol::CommandId::SetPwmTelemetry:
            if (length != 2u || data[1] > 1u)
            {
                return CommandStatus::InvalidRequest;
            }
            app.setPwmTelemetryEnabled(data[1] == 1u);
            return CommandStatus::Accepted;
        case DCMProtocol::CommandId::StartEsc:
        case DCMProtocol::CommandId::StopEsc:
        {
            if (length != 1u)
            {
                return CommandStatus::InvalidRequest;
            }
            const EscPowerButtonAction action =
                data[0] == static_cast<uint8_t>(DCMProtocol::CommandId::StartEsc)
                ? EscPowerButtonAction::Start : EscPowerButtonAction::Stop;
            if (!app.requestEscPowerButton(action))
            {
                // STOP can select Neutral even when its relay press is rejected.
                return CommandStatus::HandlerRejected;
            }
            return CommandStatus::Accepted;
        }
        default:
            return CommandStatus::InvalidRequest;
        }
    }

    bool dispatch(const can_frame &frame, App &app)
    {
        if (frame.can_id != DCMProtocol::CommandCanId ||
            frame.can_dlc == 0u || frame.can_dlc > CAN_MAX_DLEN)
        {
            return false;
        }
        CommandResponse response{};
        const CommandStatus status = dispatchMessage(frame.data, frame.can_dlc, app, response);
        if (status != CommandStatus::Accepted)
        {
            return false;
        }
        if (frame.data[0] == static_cast<uint8_t>(DCMProtocol::CommandId::SoftwareVersion))
        {
            return app.sendSoftwareVersionResponse();
        }
        return true;
    }
}
