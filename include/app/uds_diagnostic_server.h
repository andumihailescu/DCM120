#pragma once

#include <stddef.h>
#include <stdint.h>

#include "drivers/can_manager.h"
#include "app/nvm_store.h"

// One physical-addressed diagnostic server per firmware image. The upstream
// transport buffers live in static storage, outside the main App stack.
class UdsDiagnosticServer
{
public:
    struct NvmWriteAccess
    {
        void *context = nullptr;
        bool (*acquire)(void *) = nullptr;
        void (*release)(void *) = nullptr;
        NvmStore::WriteResult (*write)(void *, NvmStore::Key, const uint8_t *, size_t) = nullptr;
    };

    bool init(CANManager &can);
    bool init(CANManager &can, NvmWriteAccess access);
    void receive(const can_frame &frame);
    void cancelPendingVinWrite();
    void update(bool allowVinFlashWork = true, bool allowHardReset = false);
    bool hardResetPending() const;
    bool hardResetReady() const;
    uint8_t sessionType() const;
    uint32_t transmitFailureCount() const;
    static size_t staticStorageBytes();

private:
    CANManager *controller = nullptr;
};
