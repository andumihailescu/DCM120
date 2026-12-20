#include <array>
#include <cstdint>
#include <iostream>
#include "app/command_message_transport.h"

namespace
{
    unsigned int checks = 0u;
    unsigned int failures = 0u;
    void check(bool condition, const char *description)
    {
        ++checks;
        if (!condition)
        {
            ++failures;
            std::cerr << "FAIL: " << description << '\n';
        }
    }
    can_frame dataFrame(std::uint8_t transaction, std::uint8_t index, std::uint8_t length)
    {
        can_frame frame{};
        frame.can_id = 0x121u;
        frame.data[0] = 0x7Eu;
        frame.data[1] = 0x20u;
        frame.data[2] = transaction;
        frame.data[3] = index;
        frame.data[4] = length;
        const auto offset = static_cast<std::uint8_t>(index * 3u);
        auto count = static_cast<std::uint8_t>(length - offset);
        if (count > 3u) { count = 3u; }
        frame.can_dlc = static_cast<std::uint8_t>(5u + count);
        for (std::uint8_t byte = 0u; byte < count; ++byte)
        {
            frame.data[5u + byte] = static_cast<std::uint8_t>(offset + byte + 1u);
        }
        return frame;
    }
    can_frame ackFrame(std::uint8_t transaction, std::uint8_t index)
    {
        can_frame frame{};
        frame.can_id = 0x121u;
        frame.can_dlc = 4u;
        frame.data[0] = 0x7Eu;
        frame.data[1] = 0x23u;
        frame.data[2] = transaction;
        frame.data[3] = index;
        return frame;
    }
    void prepare()
    {
        FakeCan::sendError = MCP2515::ERROR_OK;
        FakeCan::transmittedFrames.clear();
        for (auto &control : FakeCan::transmitControl) { control = 0u; }
        FakeCan::commandAutoComplete = false;
        FakeCan::cancelStaysPending = false;
    }
    void testLengths(std::uint8_t length, std::uint32_t now)
    {
        prepare();
        CANManager can;
        check(can.init(), "initialize fixture");
        CommandMessageTransport transport;
        const std::uint8_t *request = nullptr;
        std::uint8_t requestLength = 0u;
        const auto requestFragments = static_cast<std::uint8_t>((length + 2u) / 3u);
        for (std::uint8_t index = 0u; index < requestFragments; ++index)
        {
            const auto sends = FakeCan::transmittedFrames.size();
            transport.receive(dataFrame(42u, index, length), now++, can);
            check(!transport.takeRequest(request, requestLength), "no partial execution");
            transport.update(now++, can);
            check(FakeCan::transmittedFrames.size() == sends + 1u &&
                  FakeCan::transmitted.data[1] == 0x22u &&
                  FakeCan::transmitted.data[3] == index, "matching ACK for request fragment");
            check(!transport.takeRequest(request, requestLength), "ACK acceptance is not completion");
            FakeCan::completeCommandTransmit();
            transport.update(now++, can);
            if (index == 0u && requestFragments > 1u)
            {
                const auto beforeForeign = FakeCan::transmittedFrames.size();
                transport.receive(dataFrame(41u, 1u, length), now++, can);
                transport.update(now++, can);
                check(FakeCan::transmittedFrames.size() == beforeForeign,
                      "foreign transaction cannot advance an active fragmented request");
            }
        }
        check(transport.takeRequest(request, requestLength) && requestLength == length,
              "complete request available after final ACK completion");
        for (std::uint8_t index = 0u; index < length; ++index)
        {
            check(request[index] == index + 1u, "logical command bytes preserved exactly");
        }
        check(!transport.takeRequest(request, requestLength), "request consumed once before handling");

        // Transport-level fake handler exercises response capacities independently
        // of current real commands, whose argument/reply lengths stay exact.
        std::array<std::uint8_t, 48> response{};
        const std::uint8_t responseLength = length < 2u ? 2u : length;
        for (std::uint8_t index = 0u; index < responseLength; ++index)
        {
            response[index] = static_cast<std::uint8_t>(index + 11u);
        }
        check(transport.beginResponse(response.data(), responseLength, now++), "bounded reply accepted");
        const auto replyFragments = static_cast<std::uint8_t>((responseLength + 2u) / 3u);
        for (std::uint8_t index = 0u; index < replyFragments; ++index)
        {
            transport.update(now++, can);
            check(FakeCan::transmitted.can_id == 0x120u &&
                  FakeCan::transmitted.data[1] == 0x21u &&
                  FakeCan::transmitted.data[2] == 42u &&
                  FakeCan::transmitted.data[3] == index &&
                  FakeCan::transmitted.data[4] == responseLength, "correlated response header");
            const auto offset = static_cast<std::uint8_t>(index * 3u);
            auto count = static_cast<std::uint8_t>(responseLength - offset);
            if (count > 3u) { count = 3u; }
            check(FakeCan::transmitted.can_dlc == 5u + count, "exact final response DLC");
            for (std::uint8_t byte = 0u; byte < count; ++byte)
            {
                check(FakeCan::transmitted.data[5u + byte] == response[offset + byte], "response bytes preserved");
            }
            const auto sends = FakeCan::transmittedFrames.size();
            transport.update(now++, can);
            check(FakeCan::transmittedFrames.size() == sends, "no response overtakes pending hardware");
            FakeCan::completeCommandTransmit();
            transport.update(now++, can);
            transport.update(now++, can);
            check(FakeCan::transmittedFrames.size() == sends, "wait for peer response ACK");
            transport.receive(ackFrame(42u, index), now++, can);
            check(!transport.takeRequest(request, requestLength), "reply cannot reexecute request");
        }
        const auto sends = FakeCan::transmittedFrames.size();
        transport.receive(dataFrame(43u, 0u, 1u), now++, can);
        transport.update(now++, can);
        check(FakeCan::transmittedFrames.size() == sends + 1u, "new transaction after final response ACK");
    }
    void testInactivityBoundary()
    {
        for (const std::uint32_t gap : {499999u, 500000u})
        {
            prepare();
            CANManager can;
            check(can.init(), "inactivity fixture initializes");
            CommandMessageTransport transport;
            transport.receive(dataFrame(42u, 0u, 4u), 10u, can);
            transport.update(11u, can);
            FakeCan::completeCommandTransmit();
            transport.update(12u, can);
            const auto sent = FakeCan::transmittedFrames.size();
            const std::uint32_t arrival = 12u + gap;
            transport.receive(dataFrame(42u, 1u, 4u), arrival, can);
            transport.update(arrival + 1u, can);
            const std::uint8_t *request = nullptr;
            std::uint8_t length = 0u;
            if (gap == 499999u)
            {
                check(FakeCan::transmittedFrames.size() == sent + 1u &&
                      FakeCan::transmitted.data[3] == 1u, "expected continuation accepted before expiry");
                FakeCan::completeCommandTransmit();
                transport.update(arrival + 2u, can);
                check(transport.takeRequest(request, length) && length == 4u, "early continuation completes request");
                continue;
            }
            check(FakeCan::transmittedFrames.size() == sent && !transport.takeRequest(request, length),
                  "late continuation at expiry is neither acknowledged nor dispatched");
            transport.receive(dataFrame(43u, 0u, 1u), arrival + 2u, can);
            transport.update(arrival + 3u, can);
            FakeCan::completeCommandTransmit();
            transport.update(arrival + 4u, can);
            check(transport.takeRequest(request, length) && length == 1u, "fresh index-zero request completes");
            const std::uint8_t response[]{1u, 1u};
            check(transport.beginResponse(response, sizeof(response), arrival + 5u), "fresh response begins");
            transport.update(arrival + 6u, can);
            FakeCan::completeCommandTransmit();
            transport.update(arrival + 7u, can);
            transport.receive(ackFrame(43u, 0u), arrival + 8u, can);
            transport.receive(dataFrame(44u, 0u, 1u), arrival + 9u, can);
            transport.update(arrival + 10u, can);
            check(FakeCan::transmitted.data[2] == 44u, "fresh final ACK permits another transaction");
        }
    }

    void testMalformedContinuation()
    {
        prepare();
        CANManager can;
        check(can.init(), "malformed-continuation fixture initializes");
        CommandMessageTransport transport;
        transport.receive(dataFrame(42u, 0u, 4u), 10u, can);
        transport.update(11u, can);
        FakeCan::completeCommandTransmit();
        transport.update(12u, can);
        const auto sent = FakeCan::transmittedFrames.size();
        auto malformed = dataFrame(42u, 1u, 4u);
        ++malformed.can_dlc;
        transport.receive(malformed, 13u, can);
        transport.update(14u, can);
        transport.receive(dataFrame(42u, 1u, 4u), 15u, can);
        transport.update(16u, can);
        const std::uint8_t *request = nullptr;
        std::uint8_t length = 0u;
        check(FakeCan::transmittedFrames.size() == sent && !transport.takeRequest(request, length),
              "malformed matching continuation aborts and cannot dispatch");
    }

    void testAbsoluteDeadline()
    {
        prepare();
        CANManager can;
        check(can.init(), "absolute deadline fixture initializes");
        CommandMessageTransport transport;
        const std::uint8_t *request = nullptr;
        std::uint8_t length = 0u;
        constexpr std::uint32_t start = 10u;
        const std::array<std::uint8_t, 48> response{};
        for (std::uint8_t index = 0u; index < 16u; ++index)
        {
            const auto time = start + 400000u * index;
            transport.receive(dataFrame(42u, index, length == 0u ? 48u : length), time, can);
            transport.update(time + 1u, can);
            FakeCan::completeCommandTransmit();
            transport.update(time + 2u, can);
        }
        check(transport.takeRequest(request, length) && length == 48u,
              "steady request progress is accepted beyond the inactivity limit");
        check(transport.beginResponse(response.data(), 48u, start + 6000003u),
              "absolute deadline fixture begins a maximum response");
        for (std::uint8_t index = 0u; index < 10u; ++index)
        {
            const auto time = start + 6100000u + 400000u * index;
            transport.update(time, can);
            FakeCan::completeCommandTransmit();
            transport.update(time + 1u, can);
            transport.receive(ackFrame(42u, index), time + 2u, can);
        }
        const auto sends = FakeCan::transmittedFrames.size();
        transport.update(start + 9999999u, can);
        check(FakeCan::transmittedFrames.size() == sends + 1u, "progress is allowed immediately before 10 s");
        transport.update(start + 10000000u, can);
        transport.update(start + 10000001u, can);
        transport.receive(ackFrame(42u, 10u), start + 10000002u, can);
        transport.update(start + 10000003u, can);
        check(FakeCan::transmittedFrames.size() == sends + 1u && !transport.takeRequest(request, length),
              "10 s expires despite recent progress and a late ACK cannot resume the exchange");
    }

    void testCancellation()
    {
        prepare();
        CANManager can;
        check(can.init(), "failure fixture initializes");
        CommandMessageTransport transport;
        transport.receive(dataFrame(7u, 0u, 9u), 10u, can);
        transport.update(11u, can);
        FakeCan::transmitControl[0] = 0x08u;
        FakeCan::transmitControl[1] = 0x08u;
        const std::uint8_t legacy[] = {0x04u, 0x05u, 0xDCu};
        check(!can.sendFrame(0x120u, legacy, 3u) && can.lastError() == MCP2515::ERROR_ALLTXBUSY,
              "legacy cannot steal transport buffer");
        FakeCan::cancelStaysPending = true;
        transport.update(500010u, can);
        transport.update(500011u, can);
        const auto sends = FakeCan::transmittedFrames.size();
        transport.receive(dataFrame(8u, 0u, 1u), 500012u, can);
        check(FakeCan::transmittedFrames.size() == sends &&
              FakeCan::transmitControl[0] == 0x08u && FakeCan::transmitControl[1] == 0x08u,
              "cancel quarantine cannot touch legacy sends");
        FakeCan::cancelStaysPending = false;
        transport.update(500013u, can);
        transport.receive(dataFrame(8u, 0u, 1u), 500014u, can);
        transport.update(500015u, can);
        check(FakeCan::transmitted.data[2] == 8u, "recover after cancellation clears");
        FakeCan::transmitControl[2] = 0x28u;
        transport.update(500016u, can);
        check((FakeCan::transmitControl[2] & 8u) != 0u, "arbitration loss remains pending");
        FakeCan::transmitControl[2] = 0x48u;
        transport.update(500017u, can);
        transport.update(500018u, can);
        check((FakeCan::transmitControl[2] & 8u) == 0u, "abort cancels own pending frame");
    }
}
int main()
{
    for (std::uint8_t length = 1u; length <= 48u; ++length)
    {
        testLengths(length, 100u);
    }
    testLengths(10u, 0xFFFFFFF0u);
    testCancellation();
    testInactivityBoundary();
    testMalformedContinuation();
    testAbsoluteDeadline();
    std::cout << "Command transport checks: " << checks << ", failures: " << failures << '\n';
    return failures == 0u ? 0 : 1;
}
