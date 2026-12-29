#pragma once

#include <stdint.h>

class App;

namespace DCMCommandDispatcher
{
    enum class CommandStatus : uint8_t
    {
        Accepted = 0u,
        InvalidRequest = 1u,
        HandlerRejected = 2u,
    };
    CommandStatus dispatchMessage(const uint8_t *data, uint8_t length, App &app);
}
