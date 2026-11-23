#pragma once

#include <stddef.h>
#include <stdint.h>

#include "drivers/can_manager.h"

// One physical-addressed diagnostic server per firmware image. The upstream
// transport buffers live in static storage, outside the main App stack.
class UdsDiagnosticServer
{
public:
    bool init(CANManager &can);
    void receive(const can_frame &frame);
    void update();
    uint8_t sessionType() const;
    uint32_t transmitFailureCount() const;
    static size_t staticStorageBytes();

private:
    CANManager *controller = nullptr;
};
