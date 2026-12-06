#include "app/command_message_transport.h"

#include "app/can_protocol.h"

namespace
{
    constexpr uint8_t Marker = DCMProtocol::CommandTransportMarker;
    constexpr uint8_t RequestData = 0x20u;
    constexpr uint8_t ResponseData = 0x21u;
    constexpr uint8_t RequestAck = 0x22u;
    constexpr uint8_t ResponseAck = 0x23u;

    CommandMessageTransport::Priority classifyPriority(const can_frame &frame)
    {
        using Priority = CommandMessageTransport::Priority;
        if (frame.can_dlc != 7u || frame.data[1] != RequestData ||
            frame.data[3] != 0u || frame.data[4] != 2u)
        {
            return Priority::None;
        }
        if (DCMProtocol::isEscPowerCommand(&frame.data[5], 2u) && frame.data[6] == DCMProtocol::EscPowerStop)
        {
            return Priority::Stop;
        }
        if (frame.data[5] == static_cast<uint8_t>(DCMProtocol::CommandId::SetVehicleState) &&
            DCMProtocol::decodeDriveMode(frame.data[6]) == DriveMode::Neutral)
        {
            return Priority::Neutral;
        }
        return Priority::None;
    }
}

uint8_t CommandMessageTransport::chunkLength(uint8_t index) const
{
    const uint8_t remaining = static_cast<uint8_t>(totalLength - index * 3u);
    if (remaining > 3u)
    {
        return 3u;
    }
    return remaining;
}

void CommandMessageTransport::abort(CANManager &can)
{
    // Cancellation is buffer-specific and may await a transmission in progress.
    static_cast<void>(can.cancelCommandTransmit());
    priority = Priority::None;
    state = State::Cancelling;
}

void CommandMessageTransport::reset(CANManager &can)
{
    abort(can);
}

void CommandMessageTransport::discardPendingNonStop(CANManager &can)
{
    if (!stopPending() && (state == State::Receiving || state == State::SendRequestAck ||
        state == State::WaitRequestAckTransmit || state == State::RequestReady ||
        state == State::CancelBeforePriorityAck))
    {
        abort(can);
    }
}

bool CommandMessageTransport::stopPending() const
{
    return priority == Priority::Stop &&
        (state == State::CancelBeforePriorityAck || state == State::SendRequestAck ||
         state == State::WaitRequestAckTransmit || state == State::RequestReady);
}

CommandMessageTransport::Priority CommandMessageTransport::receive(
    const can_frame &frame, uint32_t nowUs, CANManager &can)
{
    if (frame.can_id != DCMProtocol::CommandCanId || frame.can_dlc < 3u ||
        frame.can_dlc > CAN_MAX_DLEN || frame.data[0] != Marker || frame.data[2] == 0u ||
        (frame.data[1] & 0xF0u) != 0x20u)
    {
        return Priority::None;
    }

    const Priority incomingPriority = classifyPriority(frame);
    if (incomingPriority != Priority::None)
    {
        if ((state != State::Idle && state != State::Cancelling && frame.data[2] == transaction) ||
            stopPending())
        {
            return Priority::None;
        }
        // Supersede before updating the old transaction, even if its ACK just completed.
        const bool bufferAvailable = state == State::Idle || can.cancelCommandTransmit();
        transaction = frame.data[2];
        totalLength = 2u;
        requestIndex = 0u;
        receivedLength = totalLength;
        body[0] = frame.data[5];
        body[1] = frame.data[6];
        priority = incomingPriority;
        startedUs = nowUs;
        progressedUs = nowUs;
        state = bufferAvailable ? State::SendRequestAck : State::CancelBeforePriorityAck;
        return incomingPriority;
    }

    update(nowUs, can);
    if (state == State::Cancelling || state == State::CancelBeforePriorityAck ||
        (state != State::Idle && frame.data[2] != transaction))
    {
        return Priority::None;
    }
    if (state == State::WaitResponseAck && frame.data[1] == ResponseAck &&
        frame.can_dlc == 4u && frame.data[3] == responseIndex)
    {
        progressedUs = nowUs;
        if (static_cast<uint8_t>(responseIndex * 3u + chunkLength(responseIndex)) == totalLength)
        {
            state = State::Idle;
            priority = Priority::None;
        }
        else
        {
            ++responseIndex;
            state = State::SendResponse;
        }
        return Priority::None;
    }
    if (stopPending())
    {
        return Priority::None;
    }
    if ((state != State::Idle && state != State::Receiving) ||
        frame.data[1] != RequestData || frame.can_dlc < 6u)
    {
        if (state != State::Idle)
        {
            abort(can);
        }
        return Priority::None;
    }
    const uint8_t index = frame.data[3];
    const uint8_t length = frame.data[4];
    if (state == State::Idle)
    {
        if (index != 0u || length < 1u || length > body.size())
        {
            return Priority::None;
        }
        transaction = frame.data[2];
        totalLength = length;
        requestIndex = 0u;
        receivedLength = 0u;
        startedUs = nowUs;
    }
    if (index != requestIndex || length != totalLength || index >= 16u ||
        receivedLength >= totalLength || frame.can_dlc != 5u + chunkLength(index))
    {
        abort(can);
        return Priority::None;
    }
    const uint8_t count = chunkLength(index);
    for (uint8_t byte = 0u; byte < count; ++byte)
    {
        body[receivedLength + byte] = frame.data[5u + byte];
    }
    receivedLength = static_cast<uint8_t>(receivedLength + count);
    progressedUs = nowUs;
    state = State::SendRequestAck;
    return Priority::None;
}

void CommandMessageTransport::update(uint32_t nowUs, CANManager &can)
{
    if (state == State::Cancelling)
    {
        if (can.cancelCommandTransmit())
        {
            state = State::Idle;
        }
        return;
    }
    if (state == State::Idle)
    {
        return;
    }
    if (nowUs - progressedUs >= InactivityTimeoutUs ||
        nowUs - startedUs >= TransactionTimeoutUs || !can.isInitialized())
    {
        abort(can);
        return;
    }
    switch (state)
    {
    case State::CancelBeforePriorityAck:
        if (can.cancelCommandTransmit())
        {
            state = State::SendRequestAck;
        }
        break;
    case State::SendRequestAck:
    {
        const uint8_t acknowledgement[] = {Marker, RequestAck, transaction, requestIndex};
        if (can.sendCommandTransportFrame(acknowledgement, sizeof(acknowledgement)))
        {
            state = State::WaitRequestAckTransmit;
        }
        else if (can.lastError() != MCP2515::ERROR_ALLTXBUSY)
        {
            abort(can);
        }
        break;
    }
    case State::WaitRequestAckTransmit:
    case State::WaitResponseTransmit:
    {
        const CANManager::CommandTransmitStatus status = can.commandTransmitStatus();
        if (status == CANManager::CommandTransmitStatus::Complete)
        {
            progressedUs = nowUs;
            if (state == State::WaitResponseTransmit)
            {
                state = State::WaitResponseAck;
            }
            else if (receivedLength == totalLength)
            {
                responseIndex = 0u;
                state = State::RequestReady;
            }
            else
            {
                ++requestIndex;
                state = State::Receiving;
            }
        }
        else if (status == CANManager::CommandTransmitStatus::Failed)
        {
            abort(can);
        }
        else
        {
            // Pending/idle cannot advance an ordered transfer.
        }
        break;
    }
    case State::SendResponse:
    {
        const uint8_t count = chunkLength(responseIndex);
        uint8_t response[CAN_MAX_DLEN] = {Marker, ResponseData, transaction, responseIndex, totalLength};
        for (uint8_t byte = 0u; byte < count; ++byte)
        {
            response[5u + byte] = body[responseIndex * 3u + byte];
        }
        if (can.sendCommandTransportFrame(response, static_cast<uint8_t>(5u + count)))
        {
            state = State::WaitResponseTransmit;
        }
        else if (can.lastError() != MCP2515::ERROR_ALLTXBUSY)
        {
            abort(can);
        }
        break;
    }
    case State::RequestReady:
    case State::AwaitResponse:
    case State::Receiving:
    case State::WaitResponseAck:
    case State::Idle:
    case State::Cancelling:
    default:
        break;
    }
}

bool CommandMessageTransport::takeRequest(const uint8_t *&data, uint8_t &length)
{
    if (state != State::RequestReady)
    {
        return false;
    }
    // Consume before execution: response failure cannot replay the command.
    state = State::AwaitResponse;
    data = body.data();
    length = totalLength;
    return true;
}

bool CommandMessageTransport::beginResponse(const uint8_t *data, uint8_t length, uint32_t nowUs)
{
    if (state != State::AwaitResponse || data == nullptr || length < 2u || length > body.size())
    {
        return false;
    }
    for (uint8_t index = 0u; index < length; ++index)
    {
        body[index] = data[index];
    }
    totalLength = length;
    responseIndex = 0u;
    progressedUs = nowUs;
    state = State::SendResponse;
    return true;
}
