#include <cstdint>
#include <iostream>
#include "app/app.h"
#include "app/can_commands.h"
#include "config/dcm120_config.h"
#include "hardware/irq.h"

namespace
{
    int failures = 0;
    void check(bool condition, const char *description)
    {
        if (!condition)
        {
            ++failures;
            std::cerr << "FAIL: " << description << '\n';
        }
    }
    can_frame command(std::uint8_t mode)
    {
        can_frame frame{};
        frame.can_id = 0x121u;
        frame.can_dlc = 2u;
        frame.data[0] = 3u;
        frame.data[1] = mode;
        return frame;
    }
    can_frame retiredVersionRequest()
    {
        can_frame frame{};
        frame.can_id = 0x121u;
        frame.can_dlc = 1u;
        frame.data[0] = 1u;
        return frame;
    }
    void queue(const can_frame &frame, int error = MCP2515::ERROR_OK)
    {
        FakeCan::incoming.push_back(frame);
        FakeCan::receiveErrors.push_back(error);
    }
    can_frame axes(std::uint8_t throttle, std::uint8_t brake = 0u)
    {
        can_frame frame{};
        frame.can_id = 0x130u;
        frame.can_dlc = 5u;
        frame.data[0] = 19u;
        frame.data[1] = throttle;
        frame.data[2] = brake;
        frame.data[3] = 1u;
        return frame;
    }
    void sendThrottle(App &app, std::uint32_t nowUs, std::uint8_t demand)
    {
        FakeHardware::nowUs = nowUs;
        queue(axes(0u));
        queue(axes(demand));
        app.update();
        app.update();
        FakeHardware::nowUs += 10000u;
        app.update();
    }
    void testTransport()
    {
        CANManager transport;
        can_frame frame{};
        check(!transport.tryReceive(frame) &&
            transport.lastError() == MCP2515::ERROR_FAILINIT,
            "uninitialized receive is rejected");
        FakeCan::resetError = MCP2515::ERROR_FAIL;
        FakeCan::stages.clear();
        check(!transport.init() && FakeCan::stages.size() == 1u,
            "reset failure stops initialization");
        FakeCan::resetError = MCP2515::ERROR_OK;
        FakeCan::bitrateError = MCP2515::ERROR_FAIL;
        FakeCan::stages.clear();
        check(!transport.init() && FakeCan::stages.size() == 2u,
            "bitrate failure stops initialization");
        FakeCan::bitrateError = MCP2515::ERROR_OK;
        FakeCan::modeError = MCP2515::ERROR_FAIL;
        check(!transport.init() && !transport.isInitialized(),
            "mode failure leaves transport uninitialized");
        FakeCan::modeError = MCP2515::ERROR_OK;
        FakeCan::receiveInterruptSetupSucceeds = false;
        check(!transport.init() && transport.lastError() == MCP2515::ERROR_FAILINIT,
            "receive interrupt enable readback failure prevents readiness");
        FakeCan::receiveInterruptSetupSucceeds = true;
        check(transport.init() && transport.isInitialized(),
            "transport initializes after failures");
        check(FakeCan::selectedBitrate == CAN_500KBPS &&
              FakeCan::selectedClock == MCP_8MHZ,
              "isolated CAN configuration selects 500 kbit/s with retained 8 MHz oscillator");
        const std::uint8_t data[] = {3u, 1u};
        check(!transport.sendFrame(CAN_ERR_FLAG, data, 2u), "error TX ID rejected");
        check(!transport.sendFrame(0x800u, data, 2u), "oversized standard ID rejected");
        check(!transport.sendFrame(0x120u, nullptr, 2u), "null nonempty TX rejected");
        check(!transport.sendFrame(0x120u, data, 9u), "oversized TX payload rejected");
        check(transport.sendFrame(0x120u, data, 2u) &&
            FakeCan::transmitted.data[1] == 1u, "TX bytes retained");
        check(transport.sendFrame(CAN_EFF_FLAG | 0x12345u, data, 2u),
            "extended TX accepted by transport");
        check(transport.sendFrame(CAN_RTR_FLAG | 0x120u, nullptr, 0u),
            "empty RTR TX accepted by transport");
    }
    void testApplication()
    {
        App app;
        FakeCan::resetSawNeutral = true;
        FakeCan::resetError = MCP2515::ERROR_FAIL;
        FakeHardware::nowUs = 0u;
        check(app.init() && FakeCan::resetSawNeutral,
            "App initializes neutral before optional CAN reset");
        check(FakeHardware::gpioDirections[DCM120Config::Pins::EscRelay] && !FakeHardware::gpioLevels[DCM120Config::Pins::EscRelay],
            "default relay initializes GP21 output inactive without button press");
        const unsigned int firstResets = FakeCan::resets;
        app.setDriveMode(DriveMode::Forward);
        FakeHardware::nowUs = 999999u;
        app.update();
        check(FakeHardware::levels[7][0] == 1500u &&
            FakeCan::resets == firstResets,
            "unready CAN commands neutral before the retry is due");
        FakeHardware::nowUs = 1000000u;
        FakeCan::resetError = MCP2515::ERROR_OK;
        app.update();
        check(FakeCan::resets == firstResets + 1u && FakeCan::resetSawNeutral,
            "neutral permits due retry");
        constexpr uint irqPin = DCM120Config::Pins::CanInterrupt;
        check(irqPin == 20u && DCM120Config::Pins::EscRelay == 21u &&
            !FakeHardware::gpioDirections[irqPin] && FakeHardware::rawIrqPin == irqPin &&
            FakeHardware::gpioIrqMask[irqPin] == GPIO_IRQ_EDGE_FALL && FakeCan::receiveInterruptEnabled &&
            FakeHardware::gpioBankIrqEnabled && FakeHardware::irqCallback == nullptr,
            "default GP20 receives falling-edge IRQ and retry enables controller RX interrupts");
        const auto idleReads = FakeCan::reads;
        app.update();
        check(FakeCan::reads == idleReads, "idle high INT incurs no CAN receive SPI calls");

        FakeHardware::gpioIrqEvents[irqPin] = GPIO_IRQ_EDGE_FALL;
        FakeHardware::rawIrqHandler();
        check(FakeCan::reads == idleReads && FakeHardware::gpioIrqEvents[irqPin] == 0u,
            "ISR acknowledges the edge without CAN SPI");
        app.update();
        check(FakeCan::reads == idleReads + 1u, "latched edge schedules one foreground check even after INT rises");
        app.update();
        check(FakeCan::reads == idleReads + 1u, "consumed falling edge does not repoll");

        sendThrottle(app, 1002001u, 255u);
        // Real App/dispatcher/drive path must ignore malformed, reserved and
        // flagged commands after initialization, without selecting Neutral.
        app.setDriveMode(DriveMode::Forward);
        can_frame malformed = command(1u);
        malformed.can_dlc = 3u;
        queue(malformed);
        can_frame reserved = command(1u);
        reserved.data[0] = 2u;
        queue(reserved);
        can_frame flagged = command(1u);
        flagged.can_id |= CAN_RTR_FLAG;
        queue(flagged);
        can_frame longVersion = retiredVersionRequest();
        longVersion.can_dlc = 2u;
        queue(longVersion);
        can_frame flaggedVersion = retiredVersionRequest();
        flaggedVersion.can_id |= CAN_EFF_FLAG;
        queue(flaggedVersion);
        const unsigned int ignoredSends = FakeCan::sends;
        app.update();
        check(app.driveMode() == DriveMode::Forward &&
            FakeHardware::levels[7][0] == 1512u && FakeCan::sends == ignoredSends,
            "ignored commands leave actual App mode and throttle unchanged");

        const unsigned int sendsBeforeRetiredCommand = FakeCan::sends;
        queue(retiredVersionRequest());
        app.update();
        check(FakeCan::sends == sendsBeforeRetiredCommand &&
            app.driveMode() == DriveMode::Forward && FakeHardware::levels[7][0] == 1512u,
            "retired version command is silent and leaves mode and throttle unchanged");
        queue(retiredVersionRequest());
        queue(command(1u));
        can_frame forwarded{};
        forwarded.can_id = 0x121u;
        forwarded.can_dlc = 7u;
        forwarded.data[0] = 0x7Eu;
        forwarded.data[1] = 0x20u;
        forwarded.data[2] = 11u;
        forwarded.data[4] = 2u;
        forwarded.data[5] = 3u;
        forwarded.data[6] = 1u;
        // Each alias uses the same valid Neutral request body as the control.
        for (const canid_t identifier : {0x122u, 0x121u | CAN_EFF_FLAG,
                                        0x121u | CAN_RTR_FLAG, 0x121u | CAN_ERR_FLAG})
        {
            auto alias = forwarded;
            alias.can_id = identifier;
            queue(alias);
            app.update();
            check(FakeCan::sends == sendsBeforeRetiredCommand && app.driveMode() == DriveMode::Forward,
                  "wrong or flagged command ID cannot dispatch Neutral or send an ACK");
        }
        queue(forwarded);
        app.update();
        check(FakeCan::sends == sendsBeforeRetiredCommand + 1u &&
            app.driveMode() == DriveMode::Neutral,
            "raw inputs are silent, while a framed Neutral takes effect and is acknowledged");
        app.update();
        app.update();
        app.setDriveMode(DriveMode::Forward);

        const unsigned int readsBefore = FakeCan::reads;
        queue(command(1u), MCP2515::ERROR_FAIL);
        for (unsigned int index = 0; index < 8u; ++index)
        {
            queue(command(0u));
        }
        app.update();
        check(FakeCan::reads == readsBefore + 8u &&
            app.driveMode() == DriveMode::Forward,
            "malformed receive continues and poll attempts are bounded at eight");
        app.update();
        check(FakeCan::reads == readsBefore + 10u,
            "next update drains remaining frame then stops on no-message");
        sendThrottle(app, 2000000u, 100u);
        app.update();
        check(app.driveMode() == DriveMode::Forward &&
            FakeHardware::levels[7][0] == 1512u,
            "fresh centered-then-demand CAN sample reaches existing throttle PWM");
        app.setMotorDirection(MotorDirection::Reverse);
        check(app.driveMode() == DriveMode::Reverse,
            "public motor-direction API still selects drive mode");
        FakeHardware::nowUs += 20000u;
        app.update();
        check(app.motorDirection() == MotorDirection::Reverse,
            "public direction getter follows guarded AUX update");

        app.setDriveMode(DriveMode::Forward);
        FakeHardware::nowUs = 3000000u;
        app.update();
        sendThrottle(app, 3020000u, 100u);
        const unsigned int relayWrites = FakeHardware::gpioWrites[DCM120Config::Pins::EscRelay];
        const unsigned int sendsBeforeRemovedCommands = FakeCan::sends;
        for (std::uint8_t opcode : {std::uint8_t{0u}, std::uint8_t{2u}, std::uint8_t{4u},
            std::uint8_t{5u}, std::uint8_t{6u}})
        {
            can_frame removed = command(1u);
            removed.can_dlc = opcode == 4u ? 2u : 1u;
            removed.data[0] = opcode;
            queue(removed);
        }
        app.update();
        FakeHardware::nowUs += 30000u;
        app.update();
        check(FakeCan::sends == sendsBeforeRemovedCommands &&
            FakeHardware::gpioWrites[DCM120Config::Pins::EscRelay] == relayWrites &&
            app.driveMode() == DriveMode::Forward && FakeHardware::levels[7][0] == 1548u,
            "bare and removed commands leave CAN silent and preserve drive and relay state");
    }

    void testCanRetryDuringRelayInhibit()
    {
        App app;
        FakeHardware::nowUs = 0u;
        FakeHardware::nowUs64 = 0u;
        FakeCan::resetError = MCP2515::ERROR_FAIL;
        check(app.init(), "CAN retry fixture initializes after CAN failure");
        const auto initialResets = FakeCan::resets;
        FakeHardware::nowUs = 999900u;
        check(app.requestEscPowerButton(EscPowerButtonAction::Start), "native fixture starts relay sequence");
        FakeCan::resetError = MCP2515::ERROR_OK;
        FakeHardware::nowUs = 1000000u;
        app.update();
        check(FakeCan::resets == initialResets, "due CAN retry stays inhibited during relay sequence");
        FakeHardware::nowUs = 1100000u;
        app.update();
        FakeHardware::nowUs = 1300000u;
        app.update();
        check(FakeCan::resets == initialResets, "CAN retry waits through relay release update");
        app.update();
        check(FakeCan::resets == initialResets + 1u, "neutral and idle relay permit the overdue CAN retry");
    }

    void testCanThrottleLossAndRecovery()
    {
        check(CanThrottleInput::pulseForDemandUs(0u, 255u) == 900u &&
              CanThrottleInput::pulseForDemandUs(0u, 0u) == 1500u &&
              CanThrottleInput::pulseForDemandUs(255u, 0u) == 2100u,
              "both demand ranges reach their exact pulse anchors");
        for (unsigned int code = 0u; code <= 255u; ++code)
        {
            const auto demand = static_cast<std::uint8_t>(code);
            const auto offset = static_cast<unsigned int>(600.0 * code / 255.0 + 0.5);
            check(CanThrottleInput::pulseForDemandUs(demand, 0u) == 1500u + offset,
                  "each throttle code rounds the pulse above neutral");
            check(CanThrottleInput::pulseForDemandUs(0u, demand) == 1500u - offset,
                  "each brake code rounds the pulse below neutral");
        }

        CanThrottleInput batched;
        batched.receive(0u, 0u, 0u);
        batched.receive(255u, 0u, 1u);
        check(batched.pulseUs(100000u) == 2100u, "batch starts before the timeout");
        batched.receive(0u, 0u, 100001u);
        batched.receive(255u, 0u, 100002u);
        check(batched.pulseUs(100002u) == 1500u && batched.pulseUs(100003u) == 2100u,
              "late center and demand in one CAN batch cannot suppress the neutral timeout update");

        App app;
        FakeCan::receiveErrors.clear();
        FakeCan::incoming.clear();
        FakeCan::nextFrame = 0u;
        FakeHardware::useTime64 = true;
        FakeHardware::nowUs64 = 0xFFFFFF00u;
        FakeHardware::nowUs = static_cast<uint32_t>(FakeHardware::nowUs64);
        check(app.init(), "CAN throttle starts neutral");
        check(FakeHardware::levels[7][0] == 1500u, "startup PWM is neutral before any valid CAN demand");
        app.setDriveMode(DriveMode::Forward);
        const auto updateAt = [&](uint64_t nowUs) {
            FakeHardware::nowUs64 = nowUs;
            FakeHardware::nowUs = static_cast<uint32_t>(nowUs);
            app.update();
            app.update();
        };
        constexpr uint64_t startUs = 0xFFFFFF00u;
        queue(axes(255u));
        queue(axes(0u, 255u));
        updateAt(startUs);
        check(FakeHardware::levels[7][0] == 1500u, "startup inhibits both nonzero demands in Forward");
        queue(axes(0u));
        updateAt(startUs + 1u);
        check(FakeHardware::levels[7][0] == 1500u, "fresh center qualifies but does not apply power");
        can_frame full = axes(255u);
        full.data[0] = 0u;
        queue(full);
        constexpr uint64_t riseStartUs = startUs + 2u;
        updateAt(riseStartUs);
        for (uint64_t elapsedUs = 50000u; elapsedUs <= 500000u; elapsedUs += 50000u)
        {
            queue(full);
            updateAt(riseStartUs + elapsedUs);
        }
        check(FakeHardware::levels[7][0] == 2100u, "Comfort reaches maximum in 500 ms with fresh input");
        can_frame eco = full;
        eco.data[3] = 0u;
        queue(eco);
        constexpr uint64_t lastSampleUs = riseStartUs + 500001u;
        updateAt(lastSampleUs);
        check(FakeHardware::levels[7][0] == 1800u, "Eco selection cuts an active throttle command to its ceiling");
        can_frame wrongDlc = axes(0u);
        wrongDlc.can_dlc = 1u;
        queue(wrongDlc);
        wrongDlc.can_dlc = 2u;
        queue(wrongDlc);
        wrongDlc.can_dlc = 3u;
        queue(wrongDlc);
        wrongDlc.can_dlc = 4u;
        queue(wrongDlc);
        can_frame wrongProfile = full;
        wrongProfile.data[3] = 4u;
        queue(wrongProfile);
        can_frame wrongMode = full;
        wrongMode.data[4] = 3u;
        queue(wrongMode);
        for (canid_t identifier : {0x131u, 0x130u | CAN_EFF_FLAG,
                                  0x130u | CAN_RTR_FLAG, 0x130u | CAN_ERR_FLAG})
        {
            can_frame bad = axes(0u);
            bad.can_id = identifier;
            queue(bad);
        }
        queue(axes(0u), MCP2515::ERROR_FAIL);
        queue(axes(1u, 1u));
        updateAt(lastSampleUs + 99999u);
        check(FakeHardware::levels[7][0] == 1800u, "malformed frames cannot replace a still-fresh Eco request");
        can_frame invalidCenter = axes(0u);
        invalidCenter.can_id |= CAN_RTR_FLAG;
        queue(invalidCenter);
        updateAt(lastSampleUs + 100000u);
        check(FakeHardware::levels[7][0] == 1500u && app.driveMode() == DriveMode::Forward,
              "invalid traffic at exactly 100 ms cannot prevent the neutral timeout");
        queue(full);
        queue(axes(1u));
        queue(axes(0u, 1u));
        updateAt(lastSampleUs + 100001u);
        check(FakeHardware::levels[7][0] == 1500u, "the smallest demand on each channel remains inhibited");
        queue(axes(0u));
        updateAt(lastSampleUs + 100002u);
        queue(axes(0u, 255u));
        updateAt(lastSampleUs + 100003u);
        check(FakeHardware::levels[7][0] == 900u, "later brake demand is restored after fresh center");
        queue(full);
        updateAt(lastSampleUs + 100004u);
        updateAt(lastSampleUs + 110004u);
        check(FakeHardware::levels[7][0] > 1500u, "matching Forward request allows positive output");
        can_frame reverseRequest = full;
        reverseRequest.data[4] = 2u;
        queue(reverseRequest);
        FakeHardware::nowUs64 = lastSampleUs + 120004u;
        FakeHardware::nowUs = static_cast<uint32_t>(FakeHardware::nowUs64);
        app.update();
        check(FakeHardware::levels[7][0] == 1500u && app.driveMode() == DriveMode::Forward,
              "cyclic Reverse cuts Forward throttle in the receive update without changing gear");
        queue(reverseRequest);
        updateAt(lastSampleUs + 130004u);
        check(FakeHardware::levels[7][0] == 1500u && app.driveMode() == DriveMode::Forward,
              "a lost direction command leaves mismatch inhibited");
        can_frame acknowledgedReverse{};
        acknowledgedReverse.can_id = 0x121u;
        acknowledgedReverse.can_dlc = 7u;
        acknowledgedReverse.data[0] = 0x7Eu;
        acknowledgedReverse.data[1] = 0x20u;
        acknowledgedReverse.data[2] = 0x40u;
        acknowledgedReverse.data[4] = 2u;
        acknowledgedReverse.data[5] = 3u;
        acknowledgedReverse.data[6] = 2u;
        queue(acknowledgedReverse);
        updateAt(lastSampleUs + 140004u);
        check(app.driveMode() == DriveMode::Reverse && FakeHardware::levels[7][0] == 1500u,
              "the acknowledged command selects Reverse and begins neutral settling");
        for (const uint64_t time : {160004u, 180004u, 190004u, 200004u})
        {
            queue(reverseRequest);
            updateAt(lastSampleUs + time);
        }
        check(FakeHardware::levels[7][0] > 1500u && app.driveMode() == DriveMode::Reverse,
              "explicit Reverse plus a matching cyclic sample allows throttle after settling");
        can_frame brakeWithModeMismatch = axes(0u, 255u);
        queue(brakeWithModeMismatch);
        updateAt(lastSampleUs + 210004u);
        check(FakeHardware::levels[7][0] == 900u && app.driveMode() == DriveMode::Reverse,
              "manual brake remains available on a cyclic mode mismatch");
        updateAt(lastSampleUs + 0x100000000ULL + 100004u);
        check(FakeHardware::levels[7][0] == 1500u, "a full 32-bit timer wrap cannot revive a stale demand");
        static_cast<void>(app.requestEscPowerButton(EscPowerButtonAction::Stop));
        queue(reverseRequest);
        updateAt(lastSampleUs + 0x100000000ULL + 110004u);
        check(app.driveMode() == DriveMode::Neutral && FakeHardware::levels[7][0] == 1500u,
              "a cyclic Reverse request after STOP cannot select gear or apply throttle");
    }
}
int main()
{
    const auto &curves = DrivingThrottleCurves::Tables;
    for (std::size_t code = 0u; code < curves[0].size(); ++code)
    {
        check(curves[0][code] <= curves[1][code], "Eco requests no more throttle than Comfort");
        check(curves[1][code] <= curves[2][code], "Comfort requests no more throttle than Sport");
        check(curves[2][code] == code, "Sport maps trigger linearly");
        check(curves[3][code] >= curves[2][code], "Sport Plus requests at least as much throttle as Sport");
    }
    check(curves[0][128u] < curves[1][128u] && curves[3][128u] > curves[2][128u],
          "Eco and Sport Plus differ from the adjacent profiles at mid-trigger");
    testTransport();
    testApplication();
    testCanRetryDuringRelayInhibit();
    testCanThrottleLossAndRecovery();
    if (failures == 0)
    {
        std::cout << "PASS: actual App/CANManager ordering, recovery, polling and interface tests.\n";
    }
    return failures == 0 ? 0 : 1;
}
