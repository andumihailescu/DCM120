#include "app/uds_session_control.h"

void UdsSessionControl::negativeReply(uint8_t service, uint8_t code, Reply &reply)
{
    reply.data[0] = 0x7Fu;
    reply.data[1] = service;
    reply.data[2] = code;
    reply.length = 3u;
}

bool UdsSessionControl::processRequest(const uint8_t *data, uint8_t length, uint32_t nowUs, Reply &reply)
{
    reply = {};
    update(nowUs);
    if (data == nullptr || length == 0u || length > 7u || awaitingConfirmation)
    {
        return false;
    }
    // A complete diagnostic request pauses S3 until completion, even for NRCs.
    awaitingConfirmation = true;
    sessionChangePending = false;
    const uint8_t service = data[0];
    if (service != 0x10u && service != 0x3Eu)
    {
        negativeReply(service, 0x11u, reply);
        return true;
    }
    if (length != 2u)
    {
        negativeReply(service, 0x13u, reply);
        return true;
    }
    const uint8_t subfunction = static_cast<uint8_t>(data[1] & 0x7Fu);
    const bool suppressPositive = (data[1] & 0x80u) != 0u;
    if (service == 0x3Eu)
    {
        if (subfunction != 0u)
        {
            negativeReply(service, 0x12u, reply);
        }
        else if (!suppressPositive)
        {
            reply.data[0] = 0x7Eu;
            reply.data[1] = 0u;
            reply.length = 2u;
        }
        else
        {
            // Suppression applies only to a positive response.
        }
        return true;
    }
    if (subfunction != static_cast<uint8_t>(Session::Default) &&
        subfunction != static_cast<uint8_t>(Session::Extended))
    {
        negativeReply(service, 0x12u, reply);
        return true;
    }
    requestedSession = static_cast<Session>(subfunction);
    sessionChangePending = true;
    if (!suppressPositive)
    {
        // Project timing budgets: P2=50 ms; P2*=5000 ms in 10-ms units.
        reply.data = {0x50u, subfunction, 0x00u, 0x32u, 0x01u, 0xF4u};
        reply.length = 6u;
    }
    return true;
}

void UdsSessionControl::confirmResponse(bool success, uint32_t nowUs)
{
    if (!awaitingConfirmation)
    {
        return;
    }
    if (success && sessionChangePending)
    {
        activeSession = requestedSession;
    }
    sessionChangePending = false;
    awaitingConfirmation = false;
    lastCompletionUs = nowUs;
}

void UdsSessionControl::update(uint32_t nowUs)
{
    if (activeSession == Session::Extended && !awaitingConfirmation &&
        nowUs - lastCompletionUs >= S3TimeoutUs)
    {
        activeSession = Session::Default;
    }
}

UdsSessionControl::Session UdsSessionControl::session() const
{
    return activeSession;
}
