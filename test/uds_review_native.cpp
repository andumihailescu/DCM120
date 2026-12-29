#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <iostream>

#include "app/app.h"
#include "app/uds_diagnostic_server.h"
#include "config/persistent_data_keys.h"
#include "nvm_flash_model.h"
#include "config/dcm120_config.h"
#include "drivers/can_manager.h"
#include "hardware/gpio.h"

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

    void clockMs(std::uint64_t milliseconds)
    {
        FakeHardware::useTime64 = true;
        FakeHardware::nowUs64 = milliseconds * 1000u;
        FakeHardware::nowUs = static_cast<std::uint32_t>(FakeHardware::nowUs64);
    }

    void clearFakes()
    {
        NvmFlashModel::reset();
        FakeCan::resetError = 0;
        FakeCan::bitrateError = 0;
        FakeCan::modeError = 0;
        FakeCan::sendError = 0;
        FakeCan::udsAutoComplete = true;
        FakeCan::tx1Completed = false;
        FakeCan::commandAutoComplete = true;
        FakeCan::cancelStaysPending = false;
        FakeCan::transmittedFrames.clear();
        FakeCan::incoming.clear();
        FakeCan::receiveErrors.clear();
        FakeCan::nextFrame = 0u;
        for (auto &control : FakeCan::transmitControl) { control = 0u; }
        clockMs(1000u);
    }

    can_frame frame(std::initializer_list<std::uint8_t> bytes, canid_t id = 0x7E0u)
    {
        can_frame result{};
        result.can_id = id;
        result.can_dlc = static_cast<std::uint8_t>(bytes.size());
        std::size_t index = 0u;
        for (const auto value : bytes) { result.data[index++] = value; }
        return result;
    }

    bool framePrefix(std::initializer_list<std::uint8_t> bytes)
    {
        if (FakeCan::transmittedFrames.empty()) { return false; }
        const auto &last = FakeCan::transmittedFrames.back();
        if (last.can_id != 0x7E8u || last.can_dlc < bytes.size()) { return false; }
        std::size_t index = 0u;
        for (const auto value : bytes)
        {
            if (last.data[index++] != value) { return false; }
        }
        return true;
    }

    bool lastFrame(std::initializer_list<std::uint8_t> bytes)
    {
        return framePrefix(bytes) && FakeCan::transmittedFrames.back().can_dlc == bytes.size();
    }

    struct Fixture
    {
        CANManager can;
        UdsDiagnosticServer server;
        std::uint64_t nowMs = 1000u;
        bool allowVinWrite = true;
        bool allowVinFlashWork = true;
        bool allowHardReset = false;
        bool vinWriteHeld = false;
        unsigned int vinWriteAcquireCalls = 0u;

        bool initServer()
        {
            return server.init(can, {
                this,
                [](void *context) {
                    auto &fixture = *static_cast<Fixture *>(context);
                    ++fixture.vinWriteAcquireCalls;
                    fixture.vinWriteHeld = fixture.allowVinWrite;
                    return fixture.vinWriteHeld;
                },
                [](void *context) { static_cast<Fixture *>(context)->vinWriteHeld = false; },
                [](void *context, NvmStore::Key key, const uint8_t *data, size_t size) {
                    if (!static_cast<Fixture *>(context)->vinWriteHeld)
                    {
                        return NvmStore::WriteResult::FlashFailure;
                    }
                    return DcmPersistentData::Store.write(key, data, size);
                },
            });
        }

        Fixture()
        {
            clearFakes();
            expect(can.init() && initServer(), "fixture initializes real adapter and CANManager");
        }

        void poll(std::uint32_t elapsed = 1u)
        {
            nowMs += elapsed;
            clockMs(nowMs);
            server.update(allowVinFlashWork, allowHardReset);
        }

        void settle()
        {
            for (unsigned int index = 0u; index < 65u; ++index) { poll(); }
        }

        void request(std::initializer_list<std::uint8_t> bytes)
        {
            server.receive(frame(bytes));
            settle();
        }
    };

    // TC-UDSL-IND-001: owner-selected default/extended and TesterPresent services.
    void positiveAndSuppressedChecks()
    {
        Fixture f;
        expect(f.server.sessionType() == 1u, "initial session is default");
        expect(sizeof(UdsDiagnosticServer) < 128u && UdsDiagnosticServer::staticStorageBytes() > 8190u,
               "large vendor transport storage is static, small facade remains stack bounded");
        f.request({0x02u, 0x10u, 0x03u});
        expect(lastFrame({0x06u, 0x50u, 0x03u, 0x00u, 0x32u, 0x01u, 0xF4u}),
               "extended reply literal SF advertises 50ms and 5000ms");
        expect(f.server.sessionType() == 3u, "extended session selected");
        f.request({0x02u, 0x3Eu, 0x00u, 0xAAu, 0xBBu, 0xCCu, 0xDDu, 0xEEu});
        expect(lastFrame({0x02u, 0x7Eu, 0x00u}), "padded tester present produces literal reply");
        const auto count = FakeCan::transmittedFrames.size();
        f.request({0x02u, 0x3Eu, 0x80u});
        f.request({0x02u, 0x10u, 0x81u});
        expect(FakeCan::transmittedFrames.size() == count && f.server.sessionType() == 1u,
               "suppressed tester present and default session act without positive wire reply");
        f.request({0x02u, 0x10u, 0x83u});
        expect(FakeCan::transmittedFrames.size() == count && f.server.sessionType() == 3u,
               "suppressed extended request commits without positive reply");
        f.request({0x02u, 0x10u, 0x01u});
        expect(lastFrame({0x06u, 0x50u, 0x01u, 0x00u, 0x32u, 0x01u, 0xF4u}) &&
               f.server.sessionType() == 1u, "explicit default session reply");
    }

    // TC-UDSL-IND-002: independent literal negative vectors and service allowlist.
    void negativeAndServiceBoundaryChecks()
    {
        Fixture f;
        f.request({0x01u, 0x10u});
        expect(lastFrame({0x03u, 0x7Fu, 0x10u, 0x13u}), "short session request NRC13");
        f.request({0x02u, 0x10u, 0x82u});
        expect(lastFrame({0x03u, 0x7Fu, 0x10u, 0x12u}) && f.server.sessionType() == 1u,
               "suppressed unsupported programming subfunction still has negative response");
        f.request({0x02u, 0x3Eu, 0x81u});
        expect(lastFrame({0x03u, 0x7Fu, 0x3Eu, 0x12u}), "invalid suppressed TesterPresent NRC12");
        f.request({0x03u, 0x3Eu, 0x00u, 0xAAu});
        expect(lastFrame({0x03u, 0x7Fu, 0x3Eu, 0x13u}), "TesterPresent rejects extra payload byte");
        f.request({0x02u, 0x10u, 0x03u, 0xAAu});
        expect(f.server.sessionType() == 3u && lastFrame({0x06u, 0x50u, 0x03u, 0u, 0x32u, 1u, 0xF4u}),
               "CAN padding beyond the ISO-TP payload does not invalidate a session request");
        f.request({0x03u, 0x10u, 0x01u, 0x00u});
        expect(f.server.sessionType() == 3u && lastFrame({0x03u, 0x7Fu, 0x10u, 0x13u}),
               "extra session payload byte returns NRC13 and leaves Extended Session active");
        f.request({0x03u, 0x10u, 0x81u, 0x00u});
        expect(f.server.sessionType() == 3u && lastFrame({0x03u, 0x7Fu, 0x10u, 0x13u}),
               "suppression does not hide NRC13 or allow the malformed session change");

        constexpr std::uint8_t denied[] = {
            0x14u, 0x19u, 0x23u, 0x24u, 0x27u, 0x28u,
            0x2Au, 0x2Cu, 0x2Fu, 0x31u, 0x34u, 0x35u, 0x36u,
            0x37u, 0x38u, 0x3Du, 0x83u, 0x84u, 0x85u, 0x86u, 0x87u, 0x99u};
        for (const auto sid : denied)
        {
            f.request({0x07u, sid, 0x01u, 0x01u, 0x01u, 0x01u, 0x01u, 0x01u});
            if (!lastFrame({0x03u, 0x7Fu, sid, 0x10u}))
            {
                std::cout << "Unexpected response for out-of-scope SID " << static_cast<unsigned int>(sid);
                if (!FakeCan::transmittedFrames.empty())
                {
                    std::cout << "; last wire bytes (decimal):";
                    const auto &last = FakeCan::transmittedFrames.back();
                    for (std::uint8_t index = 0u; index < last.can_dlc; ++index)
                    {
                        std::cout << ' ' << static_cast<unsigned int>(last.data[index]);
                    }
                }
                std::cout << '\n';
            }
            expect(lastFrame({0x03u, 0x7Fu, sid, 0x10u}),
                   "out-of-scope SID returns exact current-request NRC10");
            expect(f.server.sessionType() == 3u, "unsupported SID cannot change active session");
        }

        f.request({0x02u, 0x3Eu, 0u});
        f.request({0x01u, 0x38u});
        expect(lastFrame({0x03u, 0x7Fu, 0x38u, 0x10u}),
               "short unsupported file-transfer request never replays previous positive reply");
        f.request({0x02u, 0x3Eu, 0x80u});
        f.request({0x05u, 0x38u, 0x02u, 0x00u, 0x01u, 0x41u});
        expect(lastFrame({0x03u, 0x7Fu, 0x38u, 0x10u}),
               "valid unsupported DeleteFile receives NRC10 even after suppressed request");
        f.server.receive(frame({0x10u, 0x09u, 0x38u, 0x02u, 0u, 0x05u, 0x41u, 0x42u}));
        f.poll();
        f.server.receive(frame({0x21u, 0x43u, 0x44u, 0x45u}));
        f.settle();
        expect(lastFrame({0x03u, 0x7Fu, 0x38u, 0x10u}),
               "segmented unsupported DeleteFile is denied after complete ISO-TP reassembly");
        f.request({0x02u, 0x10u, 0x01u});
        expect(lastFrame({0x06u, 0x50u, 0x01u, 0u, 0x32u, 0x01u, 0xF4u}),
               "allowlisted session request recovers after unsupported segmented service");
    }

    void hardResetDefaultSessionChecks()
    {
        Fixture f;
        f.allowHardReset = true;
        f.request({0x02u, 0x10u, 0x01u});
        expect(lastFrame({0x06u, 0x50u, 0x01u, 0u, 0x32u, 0x01u, 0xF4u}) &&
               f.server.sessionType() == 1u,
               "explicit Default Session transition establishes the starting state");
        expect(f.server.sessionType() == 1u && !f.server.hardResetPending() && !f.server.hardResetReady(),
               "fixture starts in Default Session with reset unarmed");
        for (const uint8_t subfunction : {uint8_t{0x01u}, uint8_t{0x81u}})
        {
            const auto sentCount = FakeCan::transmittedFrames.size();
            f.request({0x02u, 0x11u, subfunction});
            expect(FakeCan::transmittedFrames.size() == sentCount + 1u &&
                   lastFrame({0x03u, 0x7Fu, 0x11u, 0x7Fu}) && f.server.sessionType() == 1u &&
                   !f.server.hardResetPending() && !f.server.hardResetReady(),
                   "Default Session rejects both hard-reset forms with a fresh NRC7F and no reboot");
        }

        f.request({0x01u, 0x11u});
        expect(lastFrame({0x03u, 0x7Fu, 0x11u, 0x13u}) && !f.server.hardResetPending(),
               "missing subfunction returns NRC13 even in Default Session");
        f.request({0x03u, 0x11u, 0x01u, 0x00u});
        expect(lastFrame({0x03u, 0x7Fu, 0x11u, 0x13u}) && !f.server.hardResetPending(),
               "extra PDU byte returns NRC13 even in Default Session");
        for (const uint8_t subfunction : {uint8_t{0x02u}, uint8_t{0x41u}, uint8_t{0xC1u}})
        {
            const auto sentCount = FakeCan::transmittedFrames.size();
            f.request({0x02u, 0x11u, subfunction});
            expect(FakeCan::transmittedFrames.size() == sentCount + 1u &&
                   lastFrame({0x03u, 0x7Fu, 0x11u, 0x12u}) && !f.server.hardResetPending(),
                   "unsupported subfunction returns NRC12 even in Default Session despite bit 6 masking");
        }

        f.request({0x02u, 0x10u, 0x03u});
        expect(f.server.sessionType() == 3u, "fixture enters Extended Session before testing return to Default");
        f.request({0x02u, 0x10u, 0x01u});
        f.request({0x02u, 0x11u, 0x01u});
        expect(lastFrame({0x03u, 0x7Fu, 0x11u, 0x7Fu}) && f.server.sessionType() == 1u &&
               !f.server.hardResetPending() && !f.server.hardResetReady(),
               "explicit return to Default Session disables hard reset");

        f.request({0x02u, 0x10u, 0x03u});
        expect(f.server.sessionType() == 3u, "fixture enters Extended Session before testing S3 expiry");
        f.poll(5101u);
        f.request({0x02u, 0x11u, 0x81u});
        expect(lastFrame({0x03u, 0x7Fu, 0x11u, 0x7Fu}) && f.server.sessionType() == 1u &&
               !f.server.hardResetPending() && !f.server.hardResetReady(),
               "S3 expiry disables hard reset and does not suppress the session rejection");
    }

    void hardResetResponseChecks()
    {
        {
            Fixture f;
            f.allowHardReset = true;
            f.request({0x02u, 0x10u, 0x03u});
            FakeCan::udsAutoComplete = false;
            f.request({0x02u, 0x11u, 0x01u});
            expect(lastFrame({0x02u, 0x51u, 0x01u}) && f.server.hardResetPending() && !f.server.hardResetReady(),
                   "hard reset in Extended Session waits after submitting the exact positive frame");
            FakeCan::tx1Completed = true;
            f.poll();
            expect(!f.server.hardResetReady(), "TXREQ must clear even if the TX1IF flag is set");
            FakeCan::transmitControl[1u] = 0u;
            f.poll();
            expect(f.server.hardResetReady(), "confirmed transmission authorizes the hard reset");
        }

        Fixture rejected;
        rejected.request({0x02u, 0x10u, 0x03u});
        rejected.request({0x02u, 0x11u, 0x01u});
        expect(lastFrame({0x03u, 0x7Fu, 0x11u, 0x22u}) && !rejected.server.hardResetPending(),
               "unavailable hard reset in Extended Session returns NRC22");
        const auto rejectedCount = FakeCan::transmittedFrames.size();
        rejected.request({0x02u, 0x11u, 0x81u});
        expect(FakeCan::transmittedFrames.size() == rejectedCount + 1u &&
               lastFrame({0x03u, 0x7Fu, 0x11u, 0x22u}), "suppression does not hide a rejection");
        rejected.allowHardReset = true;
        rejected.server.receive(frame({0x03u, 0x22u, 0xF1u, 0x51u}));
        rejected.poll();
        rejected.poll(51u);
        rejected.poll();
        expect(framePrefix({0x10u, 0x08u, 0x62u}), "segmented reply waits for flow control");
        const auto firstFrameCount = FakeCan::transmittedFrames.size();
        rejected.server.receive(frame({0x02u, 0x11u, 0x81u}));
        rejected.poll();
        rejected.poll(51u);
        expect(FakeCan::transmittedFrames.size() == firstFrameCount && !rejected.server.hardResetPending(),
               "a hard reset request cannot interrupt the outstanding segmented reply");
        rejected.request({0x30u, 0x00u, 0x00u});
        expect(framePrefix({0x21u}), "outstanding reply can still complete after reset rejection");
        const auto sentCount = FakeCan::transmittedFrames.size();
        rejected.request({0x02u, 0x11u, 0x81u});
        expect(rejected.server.hardResetReady() && FakeCan::transmittedFrames.size() == sentCount,
               "suppressed hard reset becomes ready without a positive response");
    }

    void hardResetTransmitFailureChecks()
    {
        for (const bool clearRequest : {true, false})
        {
            Fixture f;
            f.allowHardReset = true;
            f.request({0x02u, 0x10u, 0x03u});
            FakeCan::udsAutoComplete = false;
            FakeCan::tx1Completed = true;
            f.request({0x02u, 0x11u, 0x01u});
            expect(!FakeCan::tx1Completed && f.server.hardResetPending() && !f.server.hardResetReady(),
                   "submission clears stale completion before waiting for a fresh TX1IF");
            if (clearRequest)
            {
                FakeCan::transmitControl[1u] = 0u;
                f.poll();
            }
            else
            {
                f.poll(101u);
            }
            expect(!f.server.hardResetPending() && f.server.transmitFailureCount() == 1u,
                   "missing TX1IF or timeout cancels reboot");
            FakeCan::udsAutoComplete = true;
            f.request({0x02u, 0x3Eu, 0x00u});
            expect(lastFrame({0x02u, 0x7Eu, 0x00u}), "diagnostics recover after reset response cancellation");
        }
    }

    // TC-UDSL-IND-003: envelope rejection and bundled ISO-TP segmented reassembly.
    void dataIdentifierChecks()
    {
        Fixture f;
        f.request({0x03u, 0x22u, 0xF1u, 0x51u});
        expect(lastFrame({0x03u, 0x7Fu, 0x22u, 0x31u}), "F151 read is denied at startup in Default Session");
        f.request({0x04u, 0x22u, 0xF1u, 0x51u, 0x00u});
        expect(lastFrame({0x03u, 0x7Fu, 0x22u, 0x13u}), "malformed F151 read returns NRC13 in Default Session");
        f.request({0x03u, 0x22u, 0xF1u, 0x86u});
        expect(lastFrame({0x04u, 0x62u, 0xF1u, 0x86u, 0x01u}), "F186 reads startup default session");
        f.request({0x02u, 0x10u, 0x03u});
        f.request({0x03u, 0x22u, 0xF1u, 0x86u});
        expect(lastFrame({0x04u, 0x62u, 0xF1u, 0x86u, 0x03u}), "F186 reads extended session");
        f.request({0x04u, 0x2Eu, 0xF1u, 0x86u, 0x01u});
        expect(lastFrame({0x03u, 0x7Fu, 0x2Eu, 0x31u}) && f.server.sessionType() == 3u, "F186 is read-only");
        f.poll(5101u);
        f.request({0x03u, 0x22u, 0xF1u, 0x86u});
        expect(lastFrame({0x04u, 0x62u, 0xF1u, 0x86u, 0x01u}), "F186 reflects S3 expiry");
        f.request({0x03u, 0x22u, 0xF1u, 0x51u});
        expect(lastFrame({0x03u, 0x7Fu, 0x22u, 0x31u}), "F151 read is denied after S3 expiry");
        f.request({0x04u, 0x22u, 0xF1u, 0x86u, 0x00u});
        expect(lastFrame({0x03u, 0x7Fu, 0x22u, 0x13u}), "F186 rejects trailing read data");
        f.request({0x04u, 0x22u, 0xF1u, 0x90u, 0x00u});
        expect(lastFrame({0x03u, 0x7Fu, 0x22u, 0x13u}), "F190 rejects trailing read data");
        const auto expectDefaultVin = [&f]()
        {
            f.request({0x03u, 0x22u, 0xF1u, 0x90u});
            expect(lastFrame({0x10u, 0x14u, 0x62u, 0xF1u, 0x90u, 0u, 0u, 0u}),
                   "unwritten VIN starts a positive 20-byte response");
            const auto firstConsecutive = FakeCan::transmittedFrames.size();
            f.request({0x30u, 0u, 0u});
            const auto &frames = FakeCan::transmittedFrames;
            const std::uint8_t expectedMiddle[] = {0x21u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
            expect(frames.size() == firstConsecutive + 2u &&
                   frames[firstConsecutive].can_id == 0x7E8u &&
                   frames[firstConsecutive].can_dlc == sizeof(expectedMiddle) &&
                   std::memcmp(frames[firstConsecutive].data, expectedMiddle, sizeof(expectedMiddle)) == 0 &&
                   lastFrame({0x22u, 0u, 0u, 0u, 0u, 0u, 0u, 0u}) &&
                   NvmFlashModel::eraseCalls == 0u && NvmFlashModel::programCalls == 0u,
                   "unwritten VIN returns all 17 zero bytes without modifying flash");
        };
        expectDefaultVin();
        f.request({0x02u, 0x10u, 0x03u});
        expect(f.server.sessionType() == 3u, "default VIN is exercised in Extended Session");
        expectDefaultVin();
        f.request({0x04u, 0x2Eu, 0xF1u, 0x90u, 0x41u});
        expect(lastFrame({0x03u, 0x7Fu, 0x2Eu, 0x13u}), "short VIN returns NRC13 in Extended Session");
        f.request({0x04u, 0x2Eu, 0xF1u, 0x51u, 0u});
        expect(lastFrame({0x03u, 0x7Fu, 0x2Eu, 0x31u}), "version DID is read-only");
        f.request({0x03u, 0x22u, 0xF1u, 0x91u});
        expect(lastFrame({0x03u, 0x7Fu, 0x22u, 0x10u}), "unknown DID read gets General Reject");
        f.request({0x04u, 0x2Eu, 0xF1u, 0x91u, 0u});
        expect(lastFrame({0x03u, 0x7Fu, 0x2Eu, 0x10u}), "unknown DID write gets General Reject");
        f.request({0x03u, 0x22u, 0xF1u, 0x89u});
        expect(lastFrame({0x03u, 0x7Fu, 0x22u, 0x10u}), "retired F189 gets General Reject");
        f.request({0x05u, 0x22u, 0xF1u, 0x51u, 0xF1u, 0x90u});
        expect(lastFrame({0x03u, 0x7Fu, 0x22u, 0x13u}), "read requires exactly one DID");

        using namespace DCM120Config::SoftwareVersion;
        f.request({0x03u, 0x22u, 0xF1u, 0x51u});
        expect(lastFrame({0x10u, 0x08u, 0x62u, 0xF1u, 0x51u, Major, Minor, Patch}),
               "Extended Session F151 read begins segmented response with compiled version");
        f.request({0x30u, 0u, 0u});
        expect(lastFrame({0x21u, IsoWeek, IsoYearShort}), "version response ends with build week and year");

        const auto writeVin = [&f](std::uint8_t lastCharacter)
        {
            f.server.receive(frame({0x10u, 0x14u, 0x2Eu, 0xF1u, 0x90u, 0x31u, 0x4Du, 0x38u}));
            f.poll();
            expect(framePrefix({0x30u}), "segmented VIN write gets flow control");
            f.server.receive(frame({0x21u, 0x47u, 0x44u, 0x4Du, 0x39u, 0x41u, 0x58u, 0x4Bu}));
            f.poll();
            f.request({0x22u, 0x50u, 0x30u, 0x34u, 0x32u, 0x37u, 0x38u, lastCharacter});
            f.settle();
        };
        f.request({0x02u, 0x10u, 0x01u});
        f.request({0x04u, 0x2Eu, 0xF1u, 0x90u, 0x41u});
        expect(lastFrame({0x03u, 0x7Fu, 0x2Eu, 0x13u}), "short VIN returns NRC13 in Default Session");
        writeVin(0x38u);
        expect(lastFrame({0x03u, 0x7Fu, 0x2Eu, 0x31u}) && f.vinWriteAcquireCalls == 0u &&
               NvmFlashModel::programCalls == 0u, "Default Session denies VIN write before acquiring the inhibit");
        expectDefaultVin();

        f.request({0x02u, 0x10u, 0x03u});
        f.poll(4860u);
        f.allowVinFlashWork = false;
        writeVin(0x38u);
        expect(lastFrame({0x03u, 0x7Fu, 0x2Eu, 0x78u}) && f.vinWriteHeld &&
               f.server.sessionType() == 3u && NvmFlashModel::programCalls == 0u,
               "VIN write is pending with the inhibit held before the S3 deadline");
        f.allowVinFlashWork = true;
        f.poll(50u);
        f.settle();
        expect(lastFrame({0x03u, 0x7Fu, 0x2Eu, 0x31u}) && !f.vinWriteHeld &&
               f.server.sessionType() == 1u && NvmFlashModel::programCalls == 0u,
               "S3 expiry aborts a pending VIN write and releases its inhibit before flash work");

        f.request({0x02u, 0x10u, 0x03u});
        f.allowVinWrite = false;
        writeVin(0x38u);
        expect(lastFrame({0x03u, 0x7Fu, 0x2Eu, 0x22u}) && NvmFlashModel::programCalls == 0u,
               "valid write without inhibit is rejected before accessing flash");
        f.allowVinWrite = true;
        writeVin(0x38u);
        expect(lastFrame({0x03u, 0x6Eu, 0xF1u, 0x90u}) && !f.vinWriteHeld &&
               NvmFlashModel::programCalls == 2u, "valid VIN write acknowledged after durable commit");
        NvmFlashModel::failProgramCall = 4u;
        writeVin(0x39u);
        expect(lastFrame({0x03u, 0x7Fu, 0x2Eu, 0x72u}) && !f.vinWriteHeld,
               "an interrupted commit returns programming failure and releases the inhibit");
        constexpr std::array<std::uint8_t, 7> invalidVinCharacters{
            0x49u, 0x4Fu, 0x51u, 0x61u, 0x20u, 0xFFu, 0x00u};
        for (const auto character : invalidVinCharacters)
        {
            writeVin(character);
            expect(lastFrame({0x03u, 0x7Fu, 0x2Eu, 0x31u}), "invalid VIN character is rejected");
        }
        f.request({0x02u, 0x10u, 0x03u});
        expect(f.server.sessionType() == 3u, "VIN readback is exercised in Extended Session");
        const auto expectStoredVin = [&f]()
        {
            f.request({0x03u, 0x22u, 0xF1u, 0x90u});
            expect(lastFrame({0x10u, 0x14u, 0x62u, 0xF1u, 0x90u, 0x31u, 0x4Du, 0x38u}),
                   "VIN read starts with the expected DID and first three VIN bytes");
            const auto firstConsecutive = FakeCan::transmittedFrames.size();
            f.request({0x30u, 0u, 0u});
            const bool hasBothFrames = FakeCan::transmittedFrames.size() == firstConsecutive + 2u;
            expect(hasBothFrames, "VIN read produces two consecutive frames");
            if (hasBothFrames)
            {
                const auto &first = FakeCan::transmittedFrames[firstConsecutive];
                const std::uint8_t expected[] = {0x21u, 0x47u, 0x44u, 0x4Du, 0x39u, 0x41u, 0x58u, 0x4Bu};
                expect(first.can_id == 0x7E8u && first.can_dlc == sizeof(expected) &&
                       std::memcmp(first.data, expected, sizeof(expected)) == 0, "VIN middle bytes match");
            }
            expect(lastFrame({0x22u, 0x50u, 0x30u, 0x34u, 0x32u, 0x37u, 0x38u, 0x38u}),
                   "VIN last seven bytes match");
        };
        expectStoredVin();

        expect(f.initServer(), "reinitialize diagnostic server");
        expectStoredVin();

        NvmFlashModel::reset();
        expect(f.initServer(), "reinitialize with empty VIN storage after loading a stored VIN");
        expectDefaultVin();
    }

    void appVinInhibitChecks()
    {
        clearFakes();
        App app;
        expect(app.init(), "initialize App for VIN drive-inhibit checks");
        uint64_t nowMs = 1000u;
        const auto update = [&](uint32_t elapsed = 1u) {
            nowMs += elapsed;
            clockMs(nowMs);
            app.update();
        };
        const auto queue = [](const can_frame &message) {
            FakeCan::incoming.push_back(message);
            FakeCan::receiveErrors.push_back(MCP2515::ERROR_OK);
        };
        const auto startVin = [&]() {
            queue(frame({0x10u, 0x14u, 0x2Eu, 0xF1u, 0x90u, '1', 'M', '8'}));
            update(60u);
            update();
        };
        const auto completeVinRequest = [&](uint8_t finalByte = '8') {
            queue(frame({0x21u, 'G', 'D', 'M', '9', 'A', 'X', 'K'}));
            queue(frame({0x22u, 'P', '0', '4', '2', '7', '8', finalByte}));
            for (unsigned int index = 0u; index < 65u; ++index) { update(); }
        };

        queue(frame({0x02u, 0x10u, 0x03u}));
        update(60u);
        update(60u);
        expect(lastFrame({0x06u, 0x50u, 0x03u, 0x00u, 0x32u, 0x01u, 0xF4u}),
               "VIN drive-inhibit checks enter Extended Session");
        for (DriveMode mode : {DriveMode::Forward, DriveMode::Reverse})
        {
            app.setDriveMode(mode);
            expect(app.driveMode() == mode, "App applies the selected mode before the VIN write");
            const auto eraseCallsBefore = NvmFlashModel::eraseCalls;
            const auto programCallsBefore = NvmFlashModel::programCalls;
            startVin();
            const auto responseCountBefore = FakeCan::transmittedFrames.size();
            completeVinRequest();
            expect(FakeCan::transmittedFrames.size() > responseCountBefore &&
                   lastFrame({0x03u, 0x7Fu, 0x2Eu, 0x22u}),
                   "App rejects a VIN write in either non-neutral drive mode");
            expect(app.driveMode() == mode, "A rejected VIN write leaves the applied drive mode unchanged");
            expect(NvmFlashModel::eraseCalls == eraseCallsBefore &&
                   NvmFlashModel::programCalls == programCallsBefore,
                   "A rejected VIN write does not erase or program flash");
        }

        app.setDriveMode(DriveMode::Neutral);
        for (unsigned int index = 0u; index < 6u; ++index) { update(25u); }
        expect(app.driveMode() == DriveMode::Neutral, "App remains in Neutral after its settling interval");
        startVin();
        FakeCan::udsAutoComplete = false;
        completeVinRequest();
        expect(lastFrame({0x03u, 0x7Fu, 0x2Eu, 0x78u}) &&
               NvmFlashModel::programCalls == 0u,
               "App waits for wire acknowledgement of ResponsePending before touching flash");
        app.setDriveMode(DriveMode::Forward);
        expect(app.driveMode() == DriveMode::Neutral &&
               !app.requestEscPowerButton(EscPowerButtonAction::Start),
               "held VIN inhibit blocks drive and ESC START");
        FakeCan::udsAutoComplete = true;
        FakeCan::transmitControl[1] = 0u;
        FakeCan::tx1Completed = true;
        queue(frame({0x00u, 0u, 0u, 1u, 0u}, 0x130u));
        queue(frame({0x00u, 255u, 0u, 1u, 0u}, 0x130u));
        queue(frame({0x7Eu, 0x20u, 0x24u, 0x00u, 0x02u, 0x03u, 0x00u}, 0x121u));
        update();
        expect(app.driveMode() == DriveMode::Neutral && NvmFlashModel::programCalls == 2u,
               "queued Forward stays inhibited on the storage completion update");
        for (unsigned int index = 0u; index < 60u; ++index) { update(); }
        expect(lastFrame({0x03u, 0x6Eu, 0xF1u, 0x90u}), "App acknowledges durable VIN");
        app.setDriveMode(DriveMode::Forward);
        update();
        expect(FakeHardware::levels[7][0] == 1500u, "buffered axes under NVM inhibit cannot rearm throttle");
        app.setDriveMode(DriveMode::Reverse);
        expect(app.driveMode() == DriveMode::Reverse, "a fresh drive command can follow completion");

        app.setDriveMode(DriveMode::Neutral);
        for (unsigned int index = 0u; index < 6u; ++index) { update(25u); }
        startVin();
        FakeCan::udsAutoComplete = false;
        completeVinRequest('9');
        expect(lastFrame({0x03u, 0x7Fu, 0x2Eu, 0x78u}),
               "changed VIN waits for a new CAN completion flag");
        FakeCan::transmitControl[1] = 0u;
        FakeCan::udsAutoComplete = true;
        update();
        expect(NvmFlashModel::programCalls == 2u,
               "controller idle without fresh TX1IF aborts F190 without touching flash");

        startVin();
        FakeCan::udsAutoComplete = false;
        completeVinRequest('9');
        FakeCan::transmitControl[1] = 0u;
        FakeCan::tx1Completed = true;
        FakeCan::udsAutoComplete = true;
        queue(frame({0x02u, 0x3Eu, 0x80u}));
        queue(frame({0x7Eu, 0x20u, 0x25u, 0x00u, 0x02u, 0x02u, 0x00u}, 0x121u));
        update();
        for (unsigned int index = 0u; index < 60u; ++index) { update(); }
        expect(lastFrame({0x03u, 0x7Fu, 0x2Eu, 0x22u}) && NvmFlashModel::programCalls == 2u,
               "a queued STOP cancels the write even after an earlier UDS frame observes TX1IF");
        startVin();
        completeVinRequest('9');
        expect(lastFrame({0x03u, 0x7Fu, 0x2Eu, 0x22u}) && NvmFlashModel::programCalls == 2u,
               "an active ESC STOP sequence prevents a new VIN write");
    }

    void envelopeAndSegmentedChecks()
    {
        for (unsigned int variant = 0u; variant < 8u; ++variant)
        {
            Fixture f;
            auto bad = frame({0x02u, 0x10u, 0x03u});
            switch (variant)
            {
            case 0u: bad.can_id = 0x7DFu; break;
            case 1u: bad.can_id |= CAN_EFF_FLAG; break;
            case 2u: bad.can_id |= CAN_RTR_FLAG; break;
            case 3u: bad.can_id |= CAN_ERR_FLAG; break;
            case 4u: bad.can_dlc = 9u; break;
            case 5u: bad.can_dlc = 0u; break;
            case 6u: bad.data[0] = 0x07u; break;
            default: bad.data[0] = 0x00u; break;
            }
            f.server.receive(bad);
            f.settle();
            expect(f.server.sessionType() == 1u && FakeCan::transmittedFrames.empty(),
                   "wrong CAN envelope or malformed single frame has no effect/reply");
        }
        Fixture f;
        f.server.receive(frame({0x10u, 0x08u, 0x10u, 0x03u, 0xAAu, 0xBBu, 0xCCu, 0xDDu}));
        f.poll();
        expect(lastFrame({0x30u, 0x08u, 0x00u}), "real bundled ISO-TP replies FlowControl to first frame");
        expect(f.server.sessionType() == 1u, "incomplete segmented request has no session effect");
        f.server.receive(frame({0x21u, 0xEEu, 0xFFu}));
        f.settle();
        expect(f.server.sessionType() == 1u && lastFrame({0x03u, 0x7Fu, 0x10u, 0x13u}),
               "real segmented request reassembles before the session length check rejects it");

        Fixture wrongSequence;
        wrongSequence.server.receive(frame({0x10u, 0x08u, 0x10u, 0x03u, 0u, 0u, 0u, 0u}));
        wrongSequence.poll();
        wrongSequence.server.receive(frame({0x22u, 0u, 0u}));
        wrongSequence.settle();
        expect(wrongSequence.server.sessionType() == 1u,
               "wrong CF sequence never evaluates a partial session request");
        wrongSequence.request({0x02u, 0x10u, 0x03u});
        expect(wrongSequence.server.sessionType() == 3u, "valid SF recovers after wrong sequence");

        Fixture timeout;
        timeout.server.receive(frame({0x10u, 0x08u, 0x10u, 0x03u, 0u, 0u, 0u, 0u}));
        timeout.poll();
        timeout.poll(1100u);
        timeout.server.receive(frame({0x21u, 0u, 0u}));
        timeout.settle();
        expect(timeout.server.sessionType() == 1u, "late CF after ISO-TP timeout has no session effect");
        timeout.request({0x02u, 0x10u, 0x03u});
        expect(timeout.server.sessionType() == 3u, "valid SF recovers after reassembly timeout");

        Fixture maximum;
        maximum.server.receive(frame({0x1Fu, 0xFFu, 0x3Eu, 0u, 0u, 0u, 0u, 0u}));
        maximum.poll();
        expect(lastFrame({0x30u, 0x08u, 0x00u}), "4095-byte first frame receives transport flow control");
        std::uint16_t remaining = 4089u;
        std::uint8_t sequence = 1u;
        while (remaining > 0u)
        {
            auto consecutive = frame({static_cast<std::uint8_t>(0x20u | sequence),
                                      0u, 0u, 0u, 0u, 0u, 0u, 0u});
            const std::uint16_t count = remaining < 7u ? remaining : 7u;
            consecutive.can_dlc = static_cast<std::uint8_t>(count + 1u);
            maximum.server.receive(consecutive);
            maximum.poll();
            remaining = static_cast<std::uint16_t>(remaining - count);
            sequence = static_cast<std::uint8_t>((sequence + 1u) & 0x0Fu);
        }
        maximum.settle();
        expect(lastFrame({0x03u, 0x7Fu, 0x3Eu, 0x13u}),
               "maximum 4095-byte reassembled TesterPresent is service-length rejected");
        maximum.request({0x02u, 0x3Eu, 0u});
        expect(lastFrame({0x02u, 0x7Eu, 0u}), "valid request recovers after maximum transport payload");
    }

    // TC-UDSL-IND-004: upstream S3 strict boundary, refresh, jitter and clock wraps.
    void timerChecks()
    {
        Fixture f;
        f.server.receive(frame({0x02u, 0x10u, 0x83u}));
        f.poll();
        const auto selected = f.nowMs;
        f.poll(5100u);
        expect(f.server.sessionType() == 3u, "S3 stays extended at exact 5100ms deadline");
        f.poll();
        expect(f.server.sessionType() == 1u, "S3 expires on first poll strictly after deadline");
        expect(f.nowMs == selected + 5101u, "S3 test uses controlled elapsed milliseconds");

        f.request({0x02u, 0x10u, 0x83u});
        f.poll(4500u);
        f.server.receive(frame({0x02u, 0x3Eu, 0x80u}));
        f.poll();
        f.settle();
        f.poll(4000u);
        expect(f.server.sessionType() == 3u, "suppressed TesterPresent extends session deadline");
        f.server.receive(frame({0x02u, 0x3Eu, 0x80u}, 0x7DFu));
        f.poll(1100u);
        expect(f.server.sessionType() == 1u, "functional traffic does not refresh physical-only session");

        Fixture unsupported;
        unsupported.request({0x02u, 0x10u, 0x83u});
        unsupported.poll(4500u);
        unsupported.request({0x05u, 0x38u, 0x02u, 0u, 1u, 0x41u});
        expect(lastFrame({0x03u, 0x7Fu, 0x38u, 0x10u}), "excluded service is negatively acknowledged near S3 deadline");
        unsupported.poll(500u);
        expect(unsupported.server.sessionType() == 1u,
               "unsupported complete PDU does not refresh extended session deadline");

        for (const auto base : {4294000ULL, 4294967200ULL})
        {
            Fixture wrapped;
            wrapped.nowMs = base;
            clockMs(base);
            expect(wrapped.server.init(wrapped.can), "clock-wrap fixture reinitializes");
            wrapped.request({0x02u, 0x10u, 0x83u});
            wrapped.poll(3000u);
            expect(wrapped.server.sessionType() == 3u, "clock crossing preserves unexpired session");
            wrapped.poll(2200u);
            expect(wrapped.server.sessionType() == 1u, "clock crossing still expires session");
        }
    }

    // TC-UDSL-IND-005: direct production CANManager ownership, no wire claims.
    void transmitOwnershipChecks()
    {
        Fixture f;
        const std::uint8_t payload[] = {0x02u, 0x7Eu, 0x00u};
        FakeCan::udsAutoComplete = false;
        expect(f.can.sendUdsFrame(payload, 3u), "UDS claims free TXB1");
        FakeCan::transmitControl[0] = 0x08u;
        FakeCan::transmitControl[1] = 0u;
        FakeCan::tx1Completed = true;
        expect(!f.can.sendFrame(0x120u, payload, 3u),
               "raw cannot steal TXB1 after TXREQ clears before UDS completion consumption");
        expect(f.can.udsTransmitStatus() == CANManager::UdsTransmitStatus::Complete,
               "UDS consumes completion and releases TXB1");
        expect(f.can.sendFrame(0x120u, payload, 3u), "raw can reuse released TXB1");
        FakeCan::transmitControl[1] = 0x08u;
        expect(f.can.cancelUdsTransmit() && FakeCan::transmitControl[1] == 0x08u,
               "unowned UDS cancellation preserves subsequent raw pending frame");
        expect(!f.can.sendUdsFrame(payload, 3u), "UDS cannot overwrite raw pending TXB1");
        FakeCan::transmitControl[1] = 0u;
        expect(f.can.sendUdsFrame(payload, 3u), "UDS claims after raw completion");
        FakeCan::transmitControl[1] = 0u;
        expect(f.can.udsTransmitStatus() == CANManager::UdsTransmitStatus::Failed,
               "TXREQ alone and a stale TX1IF cannot confirm a new transmission");
        FakeCan::transmitControl[1] = 0x08u;
        FakeCan::transmitControl[2] = 0x08u;
        FakeCan::cancelStaysPending = true;
        expect(!f.can.cancelUdsTransmit(), "delayed cancellation keeps UDS ownership");
        expect(!f.can.sendFrame(0x120u, payload, 3u), "raw blocked during delayed UDS cancellation");
        FakeCan::cancelStaysPending = false;
        expect(f.can.cancelUdsTransmit() && FakeCan::transmitControl[2] == 0x08u,
               "UDS cancellation never cancels independent TXB2 transport");

        FakeCan::sendError = MCP2515::ERROR_FAILTX;
        expect(!f.can.sendUdsFrame(payload, 3u), "failed submission still acquires defensive UDS lease");
        FakeCan::sendError = 0;
        FakeCan::transmitControl[1] = 0u;
        expect(!f.can.sendFrame(0x120u, payload, 3u), "raw cannot steal failed-submission lease before cleanup");
        expect(f.server.init(f.can), "server reinitialization cancels only its existing lease");
        expect(f.can.sendFrame(0x120u, payload, 3u), "raw may reuse TXB1 after failed-submit cleanup");
        FakeCan::transmitControl[1] = 0x08u;
        expect(f.server.init(f.can) && FakeCan::transmitControl[1] == 0x08u &&
               FakeCan::transmitControl[2] == 0x08u,
               "server reinitialization preserves unowned raw TXB1 and v2 TXB2");
    }

    // TC-UDSL-IND-006: asynchronous submission is distinct from wire delivery.
    void faultAndPendingChecks()
    {
        Fixture pending;
        FakeCan::udsAutoComplete = false;
        pending.server.receive(frame({0x02u, 0x10u, 0x03u}));
        pending.poll();
        expect(pending.server.sessionType() == 3u && FakeCan::transmittedFrames.empty(),
               "upstream session commits at evaluation before response submission");
        pending.settle();
        expect(FakeCan::transmitControl[1] == 0x08u, "response remains pending in modeled controller");
        const auto sent = FakeCan::transmittedFrames.size();
        FakeCan::cancelStaysPending = true;
        pending.poll(150u);
        expect(pending.server.transmitFailureCount() == 1u, "pending TX exceeds bounded 100ms deadline");
        pending.poll(5100u);
        expect(pending.server.sessionType() == 1u, "S3 expires even while controller cancellation is delayed");
        expect(FakeCan::transmittedFrames.size() == sent, "failed diagnostic response is never replayed");
        FakeCan::cancelStaysPending = false;
        pending.poll();
        FakeCan::udsAutoComplete = true;
        pending.request({0x02u, 0x3Eu, 0u});
        expect(lastFrame({0x02u, 0x7Eu, 0u}), "new request recovers after cancellation completes");

        Fixture failed;
        FakeCan::sendError = MCP2515::ERROR_FAILTX;
        failed.request({0x02u, 0x10u, 0x03u});
        expect(failed.server.sessionType() == 3u && failed.server.transmitFailureCount() == 1u,
               "driver submission failure does not roll back library session");
        const auto failuresBefore = failed.server.transmitFailureCount();
        failed.settle();
        expect(failed.server.transmitFailureCount() == failuresBefore,
               "single failed exchange has bounded failure accounting without retry");
        FakeCan::sendError = 0;
        failed.request({0x01u, 0x38u});
        expect(lastFrame({0x03u, 0x7Fu, 0x38u, 0x10u}),
               "failed-transfer transport reinitialization re-installs complete-PDU SID gate");
        failed.request({0x02u, 0x10u, 0x01u});
        expect(failed.server.sessionType() == 1u && lastFrame({0x06u, 0x50u, 0x01u, 0u, 0x32u, 1u, 0xF4u}),
               "new session request works after failed submission cleanup");
    }

    // TC-UDSL-IND-007: actual App dispatch retains control boundaries.
    void appIsolationChecks()
    {
        clearFakes();
        App app;
        expect(app.init(), "actual App initializes for diagnostic isolation checks");
        const auto resetCount = FakeCan::resets;
        const auto relayPin = DCM120Config::Pins::EscRelay;
        const auto writes = FakeHardware::gpioWrites[relayPin];
        const auto queue = [](const can_frame &value)
        {
            FakeCan::incoming.push_back(value);
            FakeCan::receiveErrors.push_back(MCP2515::ERROR_OK);
        };
        queue(frame({0x02u, 0x10u, 0x03u}));
        queue(frame({0x02u, 0x11u, 0x02u}));
        queue(frame({0x04u, 0x2Fu, 0x00u, 0x01u, 0x03u}));
        for (std::uint64_t tick = 1001u; tick < 1250u; ++tick)
        {
            clockMs(tick);
            app.update();
        }
        expect(app.driveMode() == DriveMode::Neutral && FakeHardware::levels[7u][0] == 1500u,
               "diagnostics and rejected control/reset requests leave throttle neutral");
        expect(FakeCan::resets == resetCount && FakeHardware::gpioWrites[relayPin] == writes,
               "diagnostics neither reset CAN controller nor change configured modeled relay");
        queue(frame({0x7Eu, 0x20u, 0x24u, 0x00u, 0x02u, 0x03u, 0x00u}, 0x121u));
        clockMs(1251u);
        app.update();
        app.update();
        expect(app.driveMode() == DriveMode::Forward, "framed drive command retains dispatcher routing");
        queue(frame({0x02u, 0x3Eu, 0x80u}));
        queue(frame({0x7Eu, 0x20u, 0x25u, 0x00u, 0x02u, 0x02u, 0x00u}, 0x121u));
        clockMs(1252u);
        app.update();
        expect(app.driveMode() == DriveMode::Neutral, "framed STOP remains effective with diagnostic traffic");
    }

    void appHardResetChecks()
    {
        clearFakes();
        App app;
        expect(app.init(), "initialize App for hard reset checks");
        std::uint64_t nowMs = 1000u;
        const auto update = [&](uint32_t elapsed = 1u) {
            nowMs += elapsed;
            clockMs(nowMs);
            app.update();
        };
        const auto queue = [](const can_frame &message) {
            FakeCan::incoming.push_back(message);
            FakeCan::receiveErrors.push_back(MCP2515::ERROR_OK);
        };
        const auto resetRequest = frame({0x02u, 0x11u, 0x01u});
        update();
        update(30u);
        queue(resetRequest);
        update();
        update(60u);
        expect(lastFrame({0x03u, 0x7Fu, 0x11u, 0x7Fu}) && !app.hardResetReady(),
               "settled startup Neutral in Default Session rejects hard reset");
        queue(frame({0x02u, 0x10u, 0x03u}));
        update();
        update(60u);
        expect(lastFrame({0x06u, 0x50u, 0x03u, 0x00u, 0x32u, 0x01u, 0xF4u}),
               "App enters Extended Session before checking the hard-reset interlock");

        app.setDriveMode(DriveMode::Forward);
        queue(resetRequest);
        update();
        update(60u);
        expect(lastFrame({0x03u, 0x7Fu, 0x11u, 0x22u}) && app.driveMode() == DriveMode::Forward,
               "Forward rejects hard reset without changing drive mode");

        app.setDriveMode(DriveMode::Neutral);
        const auto sentCount = FakeCan::transmittedFrames.size();
        queue(resetRequest);
        update();
        update(60u);
        expect(FakeCan::transmittedFrames.size() == sentCount + 1u &&
               lastFrame({0x03u, 0x7Fu, 0x11u, 0x22u}) && !app.hardResetReady(),
               "unsettled Neutral in Extended Session rejects hard reset");

        FakeCan::udsAutoComplete = false;
        queue(resetRequest);
        queue(frame({0x7Eu, 0x20u, 0x24u, 0x00u, 0x02u, 0x03u, 0x00u}, 0x121u));

        update();
        update(60u);
        queue(frame({0x7Eu, 0x23u, 0x24u, 0u}, 0x121u));
        update();
        const bool resetReplySent = std::any_of(FakeCan::transmittedFrames.begin(), FakeCan::transmittedFrames.end(),
            [](const can_frame &sent) { return sent.can_id == 0x7E8u && sent.data[1] == 0x51u; });
        expect(resetReplySent && app.driveMode() == DriveMode::Neutral &&
               !app.hardResetReady() && !app.requestEscPowerButton(EscPowerButtonAction::Start),
               "accepted reset inhibits same-batch drive and START before its response completes");

        FakeCan::commandAutoComplete = false;
        queue(frame({0x7Eu, 0x20u, 0x0Cu, 0x00u, 0x02u, 0x03u, 0x00u}, 0x121u));
        queue(frame({0x00u, 0u, 0u, 1u, 0u}, 0x130u));
        queue(frame({0x00u, 255u, 0u, 1u, 0u}, 0x130u));
        update();
        expect((FakeCan::transmitControl[2u] & 0x08u) != 0u, "framed drive has a pending ACK during reset inhibit");
        FakeCan::transmitControl[1u] = 0u;
        update();
        FakeCan::completeCommandTransmit();
        update();
        expect(!app.hardResetReady() && app.driveMode() == DriveMode::Neutral,
               "reset cancellation discards a pending framed drive command");
        app.setDriveMode(DriveMode::Forward);
        update();
        expect(app.driveMode() == DriveMode::Forward && FakeHardware::levels[7u][0] == 1500u,
               "fresh drive mode is accepted after cancellation but old axes cannot rearm throttle");

        app.setDriveMode(DriveMode::Neutral);
        update();
        update(30u);
        queue(resetRequest);
        update();
        update(60u);
        expect(lastFrame({0x02u, 0x51u, 0x01u}) && !app.hardResetReady(), "fresh reset waits for confirmation");
        FakeCan::transmitControl[1u] = 0u;
        FakeCan::tx1Completed = true;
        queue(frame({0x7Eu, 0x20u, 0x25u, 0x00u, 0x02u, 0x02u, 0x00u}, 0x121u));
        update();
        expect(!app.hardResetReady(), "STOP awaiting its request ACK delays reboot");
        FakeCan::completeCommandTransmit();
        update();
        if (DCM120Config::EscRelay::Enabled)
        {
            expect(!app.hardResetReady(), "STOP in the confirmation batch delays reboot");
            update(30u);
            expect(!app.hardResetReady() && gpio_get(DCM120Config::Pins::EscRelay) == DCM120Config::EscRelay::ActiveHigh,
                   "confirmed reboot waits while the modeled STOP output is asserted");
            update(DCM120Config::EscRelay::StopPressUs / 1000u + 1u);
        }
        expect(app.hardResetReady(), "App releases the reboot after STOP completes");
    }
}

int main()
{
    positiveAndSuppressedChecks();
    negativeAndServiceBoundaryChecks();
    hardResetDefaultSessionChecks();
    hardResetResponseChecks();
    hardResetTransmitFailureChecks();
    dataIdentifierChecks();
    appVinInhibitChecks();
    envelopeAndSegmentedChecks();
    timerChecks();
    transmitOwnershipChecks();
    faultAndPendingChecks();
    appIsolationChecks();
    appHardResetChecks();
    std::cout << "Independent UDS library checks: " << checks << "; failures: " << failures << '\n';
    return failures == 0u ? 0 : 1;
}
