#pragma once

#include <array>
#include <stdint.h>

// Limited session services; this class has no actuator or reset access.
class UdsSessionControl
{
public:
    enum class Session : uint8_t
    {
        Default = 0x01u,
        Extended = 0x03u,
    };
    struct Reply
    {
        std::array<uint8_t, 6> data{};
        uint8_t length = 0u;
    };

    bool processRequest(const uint8_t *data, uint8_t length, uint32_t nowUs, Reply &reply);
    void confirmResponse(bool success, uint32_t nowUs);
    void update(uint32_t nowUs);
    Session session() const;

private:
    static void negativeReply(uint8_t service, uint8_t code, Reply &reply);
    static constexpr uint32_t S3TimeoutUs = 5000000u;
    Session activeSession = Session::Default;
    Session requestedSession = Session::Default;
    bool sessionChangePending = false;
    bool awaitingConfirmation = false;
    uint32_t lastCompletionUs = 0u;
};
