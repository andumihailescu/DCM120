#pragma once

class App;
struct can_frame;

namespace DCMCommandDispatcher
{
    // Returns a recognized handler's result after exact payload validation.
    // False includes ignored frames and failed version-response queue attempts.
    bool dispatch(const can_frame &frame, App &app);
}
