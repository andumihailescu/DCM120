#pragma once

#include <array>
#include <stdint.h>

class App;
struct can_frame;

namespace DCMCommandDispatcher
{
    enum class CommandStatus : uint8_t
    {
        Accepted = 0u,
        InvalidRequest = 1u,
        HandlerRejected = 2u,
    };
    struct CommandResponse
    {
        std::array<uint8_t, 5> data{};
        uint8_t length = 0u;
    };
    CommandStatus dispatchMessage(const uint8_t *data, uint8_t length, App &app, CommandResponse &response);
    // Returns a recognized handler's result after exact payload validation.
    // False includes ignored frames and failed version-response queue attempts.
    bool dispatch(const can_frame &frame, App &app);
}
