#pragma once

#include <array>
#include <stdint.h>

#include "drivers/can_manager.h"

// Bounded command transport; see workspace CAN_COMMAND_TRANSPORT_V2 contract.
class CommandMessageTransport
{
public:
    enum class Priority : uint8_t { None, Neutral, Stop };
    Priority receive(const can_frame &frame, uint32_t nowUs, CANManager &can);
    void update(uint32_t nowUs, CANManager &can);
    void reset(CANManager &can);
    void discardPendingNonStop(CANManager &can);
    bool stopPending() const;
    bool takeRequest(const uint8_t *&data, uint8_t &length);
    bool beginResponse(const uint8_t *data, uint8_t length, uint32_t nowUs);

private:
    enum class State : uint8_t
    {
        Idle,
        Receiving,
        SendRequestAck,
        WaitRequestAckTransmit,
        RequestReady,
        AwaitResponse,
        SendResponse,
        WaitResponseTransmit,
        WaitResponseAck,
        Cancelling,
        CancelBeforePriorityAck,
    };

    void abort(CANManager &can);
    uint8_t chunkLength(uint8_t index) const;

    static constexpr uint32_t InactivityTimeoutUs = 500000u;
    static constexpr uint32_t TransactionTimeoutUs = 10000000u;
    std::array<uint8_t, 48> body{};
    State state = State::Idle;
    Priority priority = Priority::None;
    uint8_t transaction = 0u;
    uint8_t totalLength = 0u;
    uint8_t requestIndex = 0u;
    uint8_t responseIndex = 0u;
    uint8_t receivedLength = 0u;
    uint32_t startedUs = 0u;
    uint32_t progressedUs = 0u;
};
