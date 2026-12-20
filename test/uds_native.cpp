#include <cstdint>
#include <iostream>

#include "app/uds_diagnostic_server.h"
#include "iso14229.h"

namespace
{
    unsigned int checks = 0u;
    unsigned int failures = 0u;

    void expect(bool condition, const char *description)
    {
        ++checks;
        if (!condition)
        {
            ++failures;
            std::cerr << "FAIL: " << description << '\n';
        }
    }

    void advance(UdsDiagnosticServer &server, uint32_t milliseconds = 1u)
    {
        FakeHardware::nowUs64 += static_cast<uint64_t>(milliseconds) * 1000u;
        FakeHardware::nowUs = static_cast<uint32_t>(FakeHardware::nowUs64);
        server.update();
    }

    void maximumReassembledRequest()
    {
        static_assert(UDS_SERVER_RECV_BUF_SIZE == UDS_ISOTP_MTU,
            "Never silently truncate reassembled upstream PDUs");
        FakeHardware::useTime64 = true;
        FakeHardware::nowUs64 = 1000000u;
        FakeHardware::nowUs = 1000000u;
        FakeCan::transmittedFrames.clear();
        CANManager can;
        UdsDiagnosticServer server;
        expect(can.init() && server.init(can), "maximum request fixture initializes");

        // The maximum-length payload must reach the session length check
        // only after ISO-TP finishes reassembly.
        can_frame first{};
        first.can_id = 0x7E0u;
        first.can_dlc = 8u;
        first.data[0] = 0x1Fu;
        first.data[1] = 0xFFu;
        first.data[2] = 0x10u;
        first.data[3] = 0x03u;
        server.receive(first);
        advance(server);
        expect(server.sessionType() == 1u, "partial PDU cannot select extended session");
        uint32_t offset = 6u;
        uint8_t sequence = 1u;
        while (offset < 4095u)
        {
            can_frame consecutive{};
            consecutive.can_id = 0x7E0u;
            consecutive.data[0] = static_cast<uint8_t>(0x20u | sequence);
            uint8_t bytes = 0u;
            while (bytes < 7u && offset < 4095u)
            {
                ++bytes;
                consecutive.data[bytes] = static_cast<uint8_t>(offset & 0xFFu);
                ++offset;
            }
            consecutive.can_dlc = static_cast<uint8_t>(bytes + 1u);
            server.receive(consecutive);
            advance(server);
            if (offset < 4095u)
            {
                expect(server.sessionType() == 1u,
                    "each incomplete consecutive-frame prefix leaves session unchanged");
            }
            sequence = static_cast<uint8_t>((sequence + 1u) & 0x0Fu);
        }
        advance(server, 60u);
        advance(server);
        expect(server.sessionType() == 1u, "oversized session request leaves Default Session active");
        const auto &reply = FakeCan::transmittedFrames.back();
        expect(reply.can_id == 0x7E8u && reply.can_dlc == 4u &&
            reply.data[0] == 3u && reply.data[1] == 0x7Fu && reply.data[2] == 0x10u &&
            reply.data[3] == 0x13u,
            "maximum reassembled session request returns exact NRC13");

        // Repeated first frames exercise bounded queue rejection and timeout
        // cleanup while raw traffic owns TXB1. No raw frame may be cancelled.
        FakeCan::transmitControl[MCP2515::TXB1] = 0x08u;
        const size_t sentBefore = FakeCan::transmittedFrames.size();
        for (uint8_t index = 0u; index < 12u; ++index)
        {
            server.receive(first);
        }
        advance(server, 101u);
        expect(server.transmitFailureCount() == 1u,
            "saturated pending queue is discarded once at bounded timeout");
        expect(FakeCan::transmittedFrames.size() == sentBefore &&
            FakeCan::transmitControl[MCP2515::TXB1] == 0x08u,
            "queue flood cannot cancel or overwrite raw-owned TXB1");
        FakeCan::transmitControl[MCP2515::TXB1] = 0u;
        can_frame request{};
        request.can_id = 0x7E0u;
        request.can_dlc = 3u;
        request.data[0] = 2u;
        request.data[1] = 0x10u;
        request.data[2] = 3u;
        server.receive(request);
        advance(server);
        advance(server, 60u);
        expect(server.sessionType() == 3u, "fresh request works after bounded queue cleanup");
    }
}

int main()
{
    maximumReassembledRequest();
    std::cout << "UDS upstream maximum-PDU/queue checks: " << checks
        << "; failures: " << failures << "; static runtime bytes (host): "
        << UdsDiagnosticServer::staticStorageBytes() << '\n';
    return failures == 0u ? 0 : 1;
}
