#include "app/can_commands.h"

#include "app/can_protocol.h"
#include "app/app.h"

namespace DCMCommandDispatcher
{
    CommandStatus dispatchMessage(const uint8_t *data, uint8_t length, App &app)
    {
        if (data == nullptr || length == 0u || length > 48u)
        {
            return CommandStatus::InvalidRequest;
        }
        switch (static_cast<DCMProtocol::CommandId>(data[0]))
        {
        case DCMProtocol::CommandId::SetVehicleState:
            if (length != 2u)
            {
                return CommandStatus::InvalidRequest;
            }
            app.setDriveMode(DCMProtocol::decodeDriveMode(data[1]));
            return CommandStatus::Accepted;
        case DCMProtocol::CommandId::SetEscPower:
        {
            if (!DCMProtocol::isEscPowerCommand(data, length))
            {
                return CommandStatus::InvalidRequest;
            }
            const EscPowerButtonAction action =
                data[1] == DCMProtocol::EscPowerStart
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

}
