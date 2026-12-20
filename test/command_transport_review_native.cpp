#include <array>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <initializer_list>

#if defined(DCM_REVIEW_ACTUAL_DRIVER)
#include "boards/pico.h"
// Host-only syntax adaptation. Compile actual driver/manager/transport logic;
// the SPI fixture below models registers, not CAN arbitration or electricals.
#define asm
#define volatile(...)
#define __attribute__(...)
#include "../src/mcp2515/mcp2515.cpp"
#undef __attribute__
#undef volatile
#undef asm
#include "../src/drivers/can_manager.cpp"
#include "../src/app/command_message_transport.cpp"

spi_inst_t vendor_spi;

namespace
{
    std::uint8_t registers[256]{};
    std::uint8_t spiTransaction[32]{};
    std::size_t spiTransactionLength = 0u;
    bool holdCommandCancellation = false;
    bool holdTx2CompletionFlag = false;
    unsigned int spiModifications = 0u;
    unsigned int rx0PayloadReads = 0u;
}

uint spi_init(spi_inst_t *, std::uint32_t rate) { return rate; }
void spi_set_format(spi_inst_t *, uint, uint, uint, uint) {}
void gpio_set_function(uint, uint) {}
void gpio_init(uint) {}
void gpio_set_dir(uint, bool) {}
void gpio_put(uint, int value)
{
    if (value == 0) { spiTransactionLength = 0u; }
}
void sleep_ms(std::uint32_t) {}
absolute_time_t get_absolute_time() { return 0u; }
std::uint32_t to_ms_since_boot(absolute_time_t)
{
    static std::uint32_t elapsed = 0u;
    return elapsed++;
}

int spi_write_blocking(spi_inst_t *, const std::uint8_t *data, std::size_t count)
{
    if (spiTransactionLength + count > sizeof(spiTransaction)) { return -1; }
    std::memcpy(spiTransaction + spiTransactionLength, data, count);
    spiTransactionLength += count;
    if (spiTransaction[0] == 0xC0u)
    {
        std::memset(registers, 0, sizeof(registers));
        registers[0x0Eu] = 0x80u;
        registers[0x0Fu] = 0x80u;
    }
    else if (spiTransaction[0] == 0x02u && spiTransactionLength > 2u)
    {
        for (std::size_t index = 2u; index < spiTransactionLength; ++index)
        {
            registers[static_cast<std::uint8_t>(spiTransaction[1] + index - 2u)] =
                spiTransaction[index];
        }
    }
    else if (spiTransaction[0] == 0x05u && spiTransactionLength == 4u)
    {
        ++spiModifications;
        const std::uint8_t address = spiTransaction[1];
        const std::uint8_t mask = spiTransaction[2];
        const std::uint8_t value = spiTransaction[3];
        const bool delayedCancel = holdCommandCancellation && address == 0x50u &&
            mask == 0x08u && value == 0u;
        const bool missedTx2FlagClear = holdTx2CompletionFlag && address == 0x2Cu &&
            mask == 0x10u && value == 0u;
        if (!delayedCancel && !missedTx2FlagClear)
        {
            registers[address] = static_cast<std::uint8_t>(
                (registers[address] & ~mask) | (value & mask));
        }
        // DS20001801K section 3.3: setting TXREQ clears prior TXBnCTRL flags.
        if ((address == 0x30u || address == 0x40u || address == 0x50u) &&
            (mask & value & 0x08u) != 0u)
        {
            registers[address] &= 0x8Fu;
        }
        if (address == 0x0Fu)
        {
            registers[0x0Eu] = static_cast<std::uint8_t>(registers[address] & 0xE0u);
        }
    }
    return static_cast<int>(count);
}

int spi_read_blocking(spi_inst_t *, std::uint8_t, std::uint8_t *data, std::size_t count)
{
    if (spiTransaction[0] == 0x03u && spiTransaction[1] == 0x66u)
    {
        ++rx0PayloadReads;
    }
    for (std::size_t index = 0u; index < count; ++index)
    {
        data[index] = spiTransaction[0] == 0x03u ?
            registers[static_cast<std::uint8_t>(spiTransaction[1] + index)] : 0u;
        if (spiTransaction[0] == 0xA0u)
        {
            data[index] = static_cast<std::uint8_t>(registers[0x2Cu] & 0x03u);
        }
    }
    return static_cast<int>(count);
}
#else
#include "app/app.h"
#include "app/command_message_transport.h"
#include "app/can_commands.h"
#include "config/dcm120_config.h"
#endif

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

#if defined(DCM_REVIEW_ACTUAL_DRIVER)
    void oversizedReceiveChecks()
    {
        MCP2515 controller(&vendor_spi, 0u, 0u, 0u, 0u);
        registers[0x2Cu] = 0xA3u;
        registers[0x65u] = 0x0Fu;
        registers[0x72u] = 0x20u;
        registers[0x75u] = 0x01u;
        registers[0x76u] = 0x7Eu;
        rx0PayloadReads = 0u;
        can_frame frame{};
        expect(controller.readMessage(&frame) == MCP2515::ERROR_FAIL &&
               registers[0x2Cu] == 0xA2u && rx0PayloadReads == 0u,
               "oversized RX0 releases only its own flag without reading payload");
        expect(controller.readMessage(&frame) == MCP2515::ERROR_OK && registers[0x2Cu] == 0xA0u &&
               frame.can_id == 1u && frame.can_dlc == 1u && frame.data[0] == 0x7Eu,
               "a valid RX1 frame is delivered after discarding RX0");
    }

    void actualDriverChecks()
    {
        CANManager can;
        expect(can.init(), "actual driver/model initializes");
        expect(registers[0x2Bu] == 0x03u, "CANINTE enables only RXB0 and RXB1 interrupts");
        expect(registers[0x2Au] == 0x00u && registers[0x29u] == 0x90u &&
               registers[0x28u] == 0x82u,
               "500 kbit/s initialization writes literal CNF1/2/3=00/90/82");
        // Decode observed registers independently of vendor timing macros.
        // DS20001801K sections5.2.3/5.2.5/5.3/5.5, registers5-1 through5-3.
        // 8MHz is owner-reported crystal marking, not a measured frequency.
        const std::uint32_t oscillatorHz = 8000000u;
        const std::uint32_t prescaler = (registers[0x2Au] & 0x3Fu) + 1u;
        const std::uint32_t jumpWidthTq = (registers[0x2Au] >> 6u) + 1u;
        const std::uint32_t propagationTq = (registers[0x29u] & 0x07u) + 1u;
        const std::uint32_t phaseOneTq = ((registers[0x29u] >> 3u) & 0x07u) + 1u;
        const std::uint32_t phaseTwoTq = (registers[0x28u] & 0x07u) + 1u;
        const std::uint32_t bitLengthTq = 1u + propagationTq + phaseOneTq + phaseTwoTq;
        const std::uint32_t bitRate = oscillatorHz / (2u * prescaler * bitLengthTq);
        const std::uint32_t quantumNs = 2u * prescaler * (1000000000u / oscillatorHz);
        const std::uint32_t samplePointPermille =
            (1u + propagationTq + phaseOneTq) * 1000u / bitLengthTq;
        expect(prescaler == 1u && jumpWidthTq == 1u && propagationTq == 1u &&
               phaseOneTq == 3u && phaseTwoTq == 3u && bitLengthTq == 8u,
               "independent decode gives BRPfactor1 SJW1 Prop1 PS1=3 PS2=3 total8TQ");
        expect(quantumNs == 250u && bitRate == 500000u,
               "owner8MHz and decoded configuration yield250ns and500000bit/s");
        expect(propagationTq >= 1u && propagationTq <= 8u &&
               phaseOneTq >= 1u && phaseOneTq <= 8u &&
               phaseTwoTq >= 2u && phaseTwoTq <= 8u &&
               jumpWidthTq >= 1u && jumpWidthTq <= 4u,
               "decoded segments respect documented ranges and2TQ IPT minimum");
        expect(propagationTq + phaseOneTq >= phaseTwoTq && phaseTwoTq >= jumpWidthTq,
               "decoded segments satisfy checked section5.5 inequalities");
        expect((registers[0x29u] & 0xC0u) == 0x80u,
               "CNF2 selects explicit phaseTwo and single sampling");
        expect(samplePointPermille == 625u,
               "decoded sample point is62.5percent of nominal bit");
        std::cout << "CAN timing: CNF=00/90/82, oscillator assumption=" << oscillatorHz
                  << "Hz, TQ=" << quantumNs << "ns, bitrate=" << bitRate
                  << "bit/s, sample=" << samplePointPermille << "permille\n";
        const std::uint8_t acknowledgement[] = {0x7Eu, 0x22u, 9u, 0u};
        constexpr std::uint8_t OtherInterruptFlags = 0x0Bu;
        constexpr std::uint8_t Tx2CompletionFlag = 0x10u;
        registers[0x2Cu] = OtherInterruptFlags | Tx2CompletionFlag;
        holdTx2CompletionFlag = true;
        expect(!can.sendCommandTransportFrame(acknowledgement, 4u) &&
               can.lastError() == MCP2515::ERROR_FAILTX &&
               registers[0x50u] == 0u &&
               can.commandTransmitStatus() == CANManager::CommandTransmitStatus::Idle,
               "a stale TX2IF that cannot be cleared prevents submission");
        holdTx2CompletionFlag = false;
        expect(can.sendCommandTransportFrame(acknowledgement, 4u), "actual driver submits TXB2");
        expect(registers[0x2Cu] == OtherInterruptFlags,
               "queue clears only stale TX2IF and preserves TX1IF and RX flags");
        expect(registers[0x51u] == 0x24u && registers[0x52u] == 0u &&
               registers[0x55u] == 4u && registers[0x56u] == 0x7Eu &&
               registers[0x57u] == 0x22u && registers[0x58u] == 9u,
               "actual SPI writes the v2 request ACK on standard 0x120");
        expect(can.commandTransmitStatus() == CANManager::CommandTransmitStatus::Pending,
               "hardware acceptance does not report completion");
        expect(!can.sendCommandTransportFrame(acknowledgement, 4u) &&
               can.lastError() == MCP2515::ERROR_ALLTXBUSY,
               "pending hardware buffer cannot be overwritten");
        registers[0x50u] = 0x28u;
        expect(can.commandTransmitStatus() == CANManager::CommandTransmitStatus::Pending,
               "arbitration loss with TXREQ pending cannot advance transfer");
        registers[0x50u] = 0x00u;
        expect(can.commandTransmitStatus() == CANManager::CommandTransmitStatus::Failed,
               "idle TXB2 without a fresh TX2IF cannot confirm transmission");
        expect(can.cancelCommandTransmit() && can.sendCommandTransportFrame(acknowledgement, 4u),
               "TXB2 can be reused after a failed transmission is cancelled");
        registers[0x2Cu] |= Tx2CompletionFlag;
        expect(can.commandTransmitStatus() == CANManager::CommandTransmitStatus::Pending,
               "TX2IF cannot complete a transmission while TXREQ is set");
        registers[0x50u] = 0x18u;
        expect(can.commandTransmitStatus() == CANManager::CommandTransmitStatus::Failed,
               "TXERR is a failed command transport transmission");
        registers[0x50u] = 0x48u;
        expect(can.commandTransmitStatus() == CANManager::CommandTransmitStatus::Failed,
               "ABTF is a failed command transport transmission");
        registers[0x50u] = 0u;
        expect(can.cancelCommandTransmit() && can.sendCommandTransportFrame(acknowledgement, 4u),
               "next submission clears the previous completion flag");
        registers[0x50u] = 0u;
        registers[0x2Cu] |= Tx2CompletionFlag;
        expect(can.commandTransmitStatus() == CANManager::CommandTransmitStatus::Complete &&
               can.commandTransmitStatus() == CANManager::CommandTransmitStatus::Idle,
               "fresh TX2IF confirms an idle submission once");
        registers[0x30u] = 0x0Bu;
        registers[0x40u] = 0x09u;
        registers[0x50u] = 0x0Au;
        holdCommandCancellation = true;
        expect(!can.cancelCommandTransmit(), "in-flight cancellation remains pending");
        expect(registers[0x30u] == 0x0Bu && registers[0x40u] == 0x09u,
               "cancel touches neither legacy TX buffer");
        const auto modifications = spiModifications;
        expect(!can.sendFrame(0x120u, acknowledgement, 4u) &&
               can.lastError() == MCP2515::ERROR_ALLTXBUSY &&
               spiModifications == modifications,
               "legacy send cannot use reserved TXB2 when TXB0/1 busy");
        holdCommandCancellation = false;
        expect(can.cancelCommandTransmit() && registers[0x50u] == 0x02u &&
               (registers[0x2Cu] & OtherInterruptFlags) == OtherInterruptFlags,
               "cancel clears only TXREQ, retaining TXB2 priority");
        expect(can.commandTransmitStatus() == CANManager::CommandTransmitStatus::Idle,
               "cancel releases software ownership only after hardware is clear");
        registers[0x30u] = 0u;
        expect(can.sendFrame(0x120u, acknowledgement, 4u) &&
               (registers[0x30u] & 0x08u) != 0u && registers[0x50u] == 0x02u,
               "legacy sender uses TXB0 and preserves reserved buffer");
        MCP2515 driver;
        expect(driver.readTransmitControl(static_cast<MCP2515::TXBn>(99u)) == 0xFFu,
               "invalid TX selector cannot read outside buffer table");
        const auto beforeInvalidCancel = spiModifications;
        driver.cancelTransmit(static_cast<MCP2515::TXBn>(99u));
        expect(spiModifications == beforeInvalidCancel,
               "invalid cancel selector performs no SPI modification");
    }
#else
    void clearFakes()
    {
        FakeCan::resetError = 0;
        FakeCan::bitrateError = 0;
        FakeCan::modeError = 0;
        FakeCan::sendError = 0;
        FakeCan::commandAutoComplete = true;
        FakeCan::cancelStaysPending = false;
        FakeCan::transmittedFrames.clear();
        FakeCan::incoming.clear();
        FakeCan::receiveErrors.clear();
        FakeCan::nextFrame = 0u;
        for (auto &control : FakeCan::transmitControl) { control = 0u; }
    }
    can_frame request(std::uint8_t id, std::uint8_t index, const std::uint8_t *body, std::uint8_t length)
    {
        can_frame frame{};
        frame.can_id = 0x121u;
        frame.data[0] = 0x7Eu;
        frame.data[1] = 0x20u;
        frame.data[2] = id;
        frame.data[3] = index;
        frame.data[4] = length;
        const auto offset = static_cast<std::uint8_t>(index * 3u);
        const auto remaining = static_cast<std::uint8_t>(length - offset);
        const std::uint8_t count = remaining > 3u ? 3u : remaining;
        frame.can_dlc = static_cast<std::uint8_t>(5u + count);
        for (std::uint8_t byte = 0u; byte < count; ++byte)
        {
            frame.data[5u + byte] = body[offset + byte];
        }
        return frame;
    }
    void queue(const can_frame &frame)
    {
        FakeCan::incoming.push_back(frame);
        FakeCan::receiveErrors.push_back(MCP2515::ERROR_OK);
    }
    void transportCompletionAndConsumptionChecks()
    {
        clearFakes();
        CANManager can;
        expect(can.init(), "command transport fixture initializes");
        CommandMessageTransport transport;
        FakeCan::commandAutoComplete = false;
        const std::uint8_t command[] = {0x02u, 0x01u};
        const std::uint8_t *data = nullptr;
        std::uint8_t length = 0u;
        transport.receive(request(7u, 0u, command, 2u), 100u, can);
        expect(!transport.takeRequest(data, length), "no execution before ACK is queued");
        transport.update(101u, can);
        expect(FakeCan::transmitted.can_id == 0x120u && FakeCan::transmitted.can_dlc == 4u &&
               FakeCan::transmitted.data[0] == 0x7Eu && FakeCan::transmitted.data[1] == 0x22u &&
               FakeCan::transmitted.data[2] == 7u && FakeCan::transmitted.data[3] == 0u,
               "literal v2 request ACK follows exact short command");
        transport.update(102u, can);
        expect(!transport.takeRequest(data, length), "pending final request ACK gates execution");
        FakeCan::completeCommandTransmit();
        transport.update(103u, can);
        expect(transport.takeRequest(data, length) && length == 2u && data[0] == 0x02u && data[1] == 0x01u,
               "completed ACK exposes the entire ESC command");
        expect(!transport.takeRequest(data, length), "request consumed before response begins");
        const std::uint8_t reply[] = {0x02u, 0u};
        expect(transport.beginResponse(reply, 2u, 104u), "result begins bounded reply");
        FakeCan::sendError = MCP2515::ERROR_FAILTX;
        transport.update(105u, can);
        expect(!transport.takeRequest(data, length), "reply failure cannot replay consumed request");
        transport.update(106u, can);
        expect(!transport.takeRequest(data, length), "abort cleanup never restores consumed request");
    }
    void malformedBusyOldAndResetChecks()
    {
        const std::uint8_t body[] = {0x05u, 0x01u, 0x02u, 0x03u};
        for (unsigned int variant = 0u; variant < 6u; ++variant)
        {
            clearFakes();
            CANManager can;
            expect(can.init(), "malformed fixture initializes");
            CommandMessageTransport transport;
            transport.receive(request(7u, 0u, body, 4u), 100u, can);
            transport.update(101u, can);
            transport.update(102u, can);
            auto bad = request(7u, 1u, body, 4u);
            switch (variant)
            {
            case 0u: bad.data[3] = 0u; break;
            case 1u: bad.data[3] = 15u; break;
            case 2u: bad.data[4] = 5u; break;
            case 3u: bad.can_dlc = 7u; break;
            case 4u: bad.data[1] = 0x23u; bad.can_dlc = 4u; break;
            default: bad.data[4] = 255u; break;
            }
            transport.receive(bad, 103u, can);
            transport.update(104u, can);
            const std::uint8_t *data = nullptr;
            std::uint8_t length = 0u;
            expect(!transport.takeRequest(data, length), "malformed request never executable");
            expect(FakeCan::transmittedFrames.size() == 1u, "malformed transfer has no extra ACK");
        }
        clearFakes();
        CANManager can;
        expect(can.init(), "old traffic fixture initializes");
        CommandMessageTransport transport;
        transport.receive(request(7u, 0u, body, 4u), 100u, can);
        transport.update(101u, can);
        transport.update(102u, can);
        for (std::uint8_t type = 0x10u; type <= 0x13u; ++type)
        {
            auto old = request(7u, 0u, body, 4u);
            old.data[1] = type;
            transport.receive(old, 103u, can);
        }
        transport.receive(request(8u, 0u, body, 4u), 104u, can);
        transport.receive(request(7u, 1u, body, 4u), 105u, can);
        transport.update(106u, can);
        transport.update(107u, can);
        const std::uint8_t *data = nullptr;
        std::uint8_t length = 0u;
        expect(transport.takeRequest(data, length) && length == 4u && data[0] == 5u && data[3] == 3u,
               "old echo and different busy transaction do not corrupt active body");
        transport.reset(can);
        transport.update(108u, can);
        expect(!transport.takeRequest(data, length), "reset discards consumed/ready request state");
        auto invalid = request(9u, 0u, body, 4u);
        invalid.data[4] = 0u;
        const auto sends = FakeCan::transmittedFrames.size();
        transport.receive(invalid, 109u, can);
        invalid.data[4] = 49u;
        transport.receive(invalid, 110u, can);
        expect(FakeCan::transmittedFrames.size() == sends, "invalid idle total lengths rejected");
    }
    App &fixtureApp()
    {
        // Production permits one active PWM-input owner; reinitialize the same
        // App between cases instead of leaving dangling singleton owners.
        static App app;
        return app;
    }
    void sharedCommandValidationChecks()
    {
        clearFakes();
        FakeHardware::nowUs = 1000u;
        App &app = fixtureApp();
        expect(app.init(), "validation App initializes");
        using DCMCommandDispatcher::CommandStatus;
        const std::uint8_t retiredVersion[] = {1u};
        expect(DCMCommandDispatcher::dispatchMessage(retiredVersion, 1u, app) == CommandStatus::InvalidRequest,
               "retired logical version command is rejected");
        expect(FakeCan::transmittedFrames.empty(), "logical rejection sends no raw frame");
        std::uint8_t longCommand[48]{};
        const std::uint8_t commands[] = {1u, 2u, 3u, 4u, 5u, 6u, 0xFAu};
        for (std::uint8_t command : commands)
        {
            longCommand[0] = command;
            const auto writes = FakeHardware::gpioWrites[DCM120Config::Pins::EscRelay];
            app.setDriveMode(DriveMode::Forward);
            expect(DCMCommandDispatcher::dispatchMessage(longCommand, 48u, app) == CommandStatus::InvalidRequest &&
                   app.driveMode() == DriveMode::Forward &&
                   FakeHardware::gpioWrites[DCM120Config::Pins::EscRelay] == writes,
                   "unknown/excess arguments cannot actuate or change drive mode");
        }
        const std::uint8_t badEscAction[] = {2u, 2u};
        expect(DCMCommandDispatcher::dispatchMessage(badEscAction, 2u, app) == CommandStatus::InvalidRequest,
               "invalid ESC action is rejected");
        const std::array<DriveMode, 3> expectedModes{DriveMode::Forward, DriveMode::Neutral, DriveMode::Reverse};
        for (std::uint8_t index = 0u; index < expectedModes.size(); ++index)
        {
            const std::uint8_t driveCommand[] = {3u, index};
            expect(DCMCommandDispatcher::dispatchMessage(driveCommand, 2u, app) == CommandStatus::Accepted &&
                   app.driveMode() == expectedModes[index], "drive encoding selects the specified mode");
        }
        const std::uint8_t unknownDrive[] = {3u, 255u};
        expect(DCMCommandDispatcher::dispatchMessage(unknownDrive, 2u, app) == CommandStatus::Accepted &&
               app.driveMode() == DriveMode::Neutral, "unknown drive values still select Neutral");
    }
    void appAtomicAndStopChecks()
    {
        clearFakes();
        FakeHardware::nowUs = 1000u;
        App &app = fixtureApp();
        expect(app.init(), "actual App command fixture initializes");
        const std::uint8_t drive[] = {3u, 0u};
        FakeCan::commandAutoComplete = false;
        queue(request(12u, 0u, drive, 2u));
        app.update();
        expect(app.driveMode() == DriveMode::Neutral, "pending final ACK prevents drive execution");
        FakeCan::completeCommandTransmit();
        app.update();
        expect(app.driveMode() == DriveMode::Forward, "completed request ACK dispatches drive");
        const std::uint8_t preemptingModes[] = {0u, 1u, 255u};
        for (std::uint8_t mode : preemptingModes)
        {
            clearFakes();
            FakeHardware::nowUs = 2000u;
            App &preempted = fixtureApp();
            expect(preempted.init(), "framed priority fixture initializes");
            FakeCan::commandAutoComplete = false;
            queue(request(13u, 0u, drive, 2u));
            preempted.update();
            const std::uint8_t priority[] = {mode == 0u ? std::uint8_t{2u} : std::uint8_t{3u}, mode};
            preempted.setDriveMode(DriveMode::Reverse);
            FakeCan::cancelStaysPending = true;
            queue(request(21u, 0u, priority, 2u));
            preempted.update();
            expect(preempted.driveMode() == DriveMode::Neutral &&
                   !FakeHardware::gpioLevels[DCM120Config::Pins::EscRelay],
                   "priority selects Neutral before the new request ACK and without pressing the button");
            expect(FakeCan::transmittedFrames.size() == 1u &&
                   FakeCan::transmitted.data[1] == 0x22u && FakeCan::transmitted.data[2] == 13u &&
                   (FakeCan::transmitControl[2] & 0x08u) != 0u,
                   "only the superseded Forward ACK is pending while cancellation waits");
            FakeCan::completeCommandTransmit();
            FakeCan::cancelStaysPending = false;
            preempted.update();
            preempted.update();
            expect(FakeCan::transmittedFrames.size() == 2u &&
                   FakeCan::transmitted.data[1] == 0x22u && FakeCan::transmitted.data[2] == 21u &&
                   (FakeCan::transmitControl[2] & 0x08u) != 0u && !FakeCan::tx2Completed &&
                   preempted.driveMode() == DriveMode::Neutral &&
                   !FakeHardware::gpioLevels[DCM120Config::Pins::EscRelay],
                   "old Forward completion cannot dispatch or confirm the replacement ACK");
            FakeCan::completeCommandTransmit();
            for (unsigned int tick = 0u; tick < 10u; ++tick) { preempted.update(); }
            expect(preempted.driveMode() == DriveMode::Neutral,
                   "framed STOP/Neutral preempts older pending drive without revival");
        }
        for (unsigned int variant = 0u; variant < 6u; ++variant)
        {
            clearFakes();
            FakeHardware::nowUs = 2500u;
            App &unchanged = fixtureApp();
            expect(unchanged.init(), "malformed preemption fixture initializes");
            FakeCan::commandAutoComplete = false;
            queue(request(15u, 0u, drive, 2u));
            unchanged.update();
            const std::uint8_t stop[] = {2u, 0u};
            auto badStop = request(22u, 0u, stop, 2u);
            if (variant == 0u) { badStop.can_id |= CAN_RTR_FLAG; }
            else if (variant == 1u) { badStop.can_id = 0x111u; }
            else if (variant == 2u) { badStop.can_dlc = 6u; }
            else if (variant == 3u) { badStop.data[3] = 1u; }
            else if (variant == 4u) { badStop.data[6] = 2u; }
            else { badStop.data[6] = 1u; }
            if (variant == 5u)
            {
                // A valid START is rejected while driving and must not cancel pending work.
                unchanged.setDriveMode(DriveMode::Reverse);
            }
            queue(badStop);
            unchanged.update();
            FakeCan::completeCommandTransmit();
            unchanged.update();
            unchanged.update();
            expect(unchanged.driveMode() == DriveMode::Forward &&
                   FakeCan::transmitted.data[1] == 0x21u &&
                   FakeCan::transmitted.data[5] == 3u && FakeCan::transmitted.data[6] == 0u,
                   "only exact STOP can cancel the pending Forward command");
        }
        clearFakes();
        FakeHardware::nowUs = 3000u;
        App &partial = fixtureApp();
        expect(partial.init(), "partial request fixture initializes");
        const std::uint8_t longStart[] = {2u, 1u, 0u, 0u};
        const auto writes = FakeHardware::gpioWrites[DCM120Config::Pins::EscRelay];
        queue(request(14u, 0u, longStart, 4u));
        partial.update();
        FakeHardware::nowUs += 500000u;
        partial.update();
        expect(FakeHardware::gpioWrites[DCM120Config::Pins::EscRelay] == writes && !FakeHardware::gpioLevels[DCM120Config::Pins::EscRelay],
               "incomplete START-like message times out without relay actuation");
    }
    void appReservedConnectivityCheck()
    {
        clearFakes();
        FakeHardware::nowUs = 4000u;
        App &app = fixtureApp();
        expect(app.init(), "reserved connectivity check fixture initializes");
        app.setDriveMode(DriveMode::Forward);
        const auto relayWrites = FakeHardware::gpioWrites[DCM120Config::Pins::EscRelay];
        const std::uint8_t probe[] = {1u};
        queue(request(16u, 0u, probe, 1u));
        for (unsigned int step = 0u; step < 20u; ++step)
        {
            ++FakeHardware::nowUs;
            app.update();
        }
        const auto &frames = FakeCan::transmittedFrames;
        expect(frames.size() == 2u, "connectivity probe emits one request ACK and one status frame");
        if (frames.size() == 2u)
        {
            const can_frame &ack = frames[0];
            expect(ack.can_id == 0x120u && ack.can_dlc == 4u &&
                   ack.data[0] == 0x7Eu && ack.data[1] == 0x22u &&
                   ack.data[2] == 16u && ack.data[3] == 0u,
                   "connectivity probe receives a matching transport request ACK");
            const can_frame &reply = frames[1];
            expect(reply.can_id == 0x120u && reply.can_dlc == 7u &&
                   reply.data[0] == 0x7Eu && reply.data[1] == 0x21u &&
                   reply.data[2] == 16u && reply.data[3] == 0u && reply.data[4] == 2u &&
                   reply.data[5] == 1u && reply.data[6] == 1u,
                   "reserved command returns correlated invalid-request status without version bytes");
        }
        expect(app.driveMode() == DriveMode::Forward &&
               FakeHardware::gpioWrites[DCM120Config::Pins::EscRelay] == relayWrites,
               "connectivity probe leaves drive mode and relay unchanged");
    }

    void appFramedEscPowerChecks()
    {
        for (std::uint8_t action : {std::uint8_t{0u}, std::uint8_t{1u}})
        {
            clearFakes();
            FakeHardware::nowUs = 5000u;
            App &app = fixtureApp();
            expect(app.init(), "framed ESC command fixture initializes");
            const DriveMode initialMode = action == 0u ? DriveMode::Forward : DriveMode::Neutral;
            app.setDriveMode(initialMode);
            FakeCan::commandAutoComplete = false;
            const std::uint8_t command[] = {2u, action};
            queue(request(17u, 0u, command, 2u));
            app.update();
            expect(app.driveMode() == DriveMode::Neutral && !FakeHardware::gpioLevels[DCM120Config::Pins::EscRelay],
                   "priority STOP selects Neutral before request ACK completion without a button press");
            FakeCan::completeCommandTransmit();
            app.update();
            app.update();
            const can_frame &reply = FakeCan::transmitted;
            expect(reply.can_id == 0x120u && reply.can_dlc == 7u && reply.data[1] == 0x21u &&
                   reply.data[2] == 17u && reply.data[5] == 2u && reply.data[6] == 0u,
                   "framed ESC request returns accepted status for command 02");
            app.setDriveMode(DriveMode::Reverse);
            expect(app.driveMode() == DriveMode::Neutral && !FakeHardware::gpioLevels[DCM120Config::Pins::EscRelay],
                   "accepted framed START or STOP holds Neutral before the button press");
            const auto writesBeforePress = FakeHardware::gpioWrites[DCM120Config::Pins::EscRelay];
            FakeHardware::nowUs += DCM120Config::RcPwm::FramePeriodUs + DCM120Config::RcPwm::NeutralPulseUs;
            app.update();
            expect(FakeHardware::gpioLevels[DCM120Config::Pins::EscRelay] &&
                   FakeHardware::gpioWrites[DCM120Config::Pins::EscRelay] == writesBeforePress + 1u,
                   "confirmed framed command asserts the relay exactly once after neutral settling");
            app.update();
            expect(FakeHardware::gpioWrites[DCM120Config::Pins::EscRelay] == writesBeforePress + 1u,
                   "repeated servicing cannot assert the relay again");
        }
    }

    void appStopWithoutConfirmedAck()
    {
        clearFakes();
        FakeHardware::nowUs = 6000u;
        App &app = fixtureApp();
        expect(app.init(), "unconfirmed priority ACK fixture initializes");
        app.setDriveMode(DriveMode::Forward);
        const auto relayWrites = FakeHardware::gpioWrites[DCM120Config::Pins::EscRelay];
        FakeCan::commandAutoComplete = false;
        const std::uint8_t stop[] = {2u, 0u};
        queue(request(23u, 0u, stop, 2u));
        app.update();
        FakeHardware::nowUs += 500000u;
        app.update();
        app.update();
        expect(app.driveMode() == DriveMode::Neutral &&
               FakeHardware::gpioWrites[DCM120Config::Pins::EscRelay] == relayWrites,
               "unconfirmed STOP ACK leaves Neutral without starting the button action");
    }

    void appIdleAckWithoutCompletionFlag()
    {
        for (const bool stop : {false, true})
        {
            clearFakes();
            FakeHardware::nowUs = 6000u;
            App &app = fixtureApp();
            expect(app.init(), "idle ACK fixture initializes");
            if (stop)
            {
                app.setDriveMode(DriveMode::Forward);
            }
            const auto relayWrites = FakeHardware::gpioWrites[DCM120Config::Pins::EscRelay];
            FakeCan::commandAutoComplete = false;
            const std::uint8_t command[] = {stop ? std::uint8_t{2u} : std::uint8_t{3u}, 0u};
            queue(request(24u, 0u, command, 2u));
            app.update();
            expect(app.driveMode() == DriveMode::Neutral &&
                   (FakeCan::transmitControl[2] & 0x08u) != 0u,
                   "STOP selects Neutral immediately and Forward waits for its ACK");
            FakeCan::transmitControl[2] = 0u;
            app.update();
            FakeHardware::nowUs += 50000u;
            app.update();
            expect(app.driveMode() == DriveMode::Neutral &&
                   FakeHardware::gpioWrites[DCM120Config::Pins::EscRelay] == relayWrites &&
                   FakeCan::transmittedFrames.size() == 1u,
                   "idle TXB2 without TX2IF prevents dispatch and an application response");
        }
    }

#endif
}

int main()
{
#if defined(DCM_REVIEW_ACTUAL_DRIVER)
    actualDriverChecks();
    oversizedReceiveChecks();
#else
    transportCompletionAndConsumptionChecks();
    malformedBusyOldAndResetChecks();
    sharedCommandValidationChecks();
    appAtomicAndStopChecks();
    appReservedConnectivityCheck();
    appFramedEscPowerChecks();
    appStopWithoutConfirmedAck();
    appIdleAckWithoutCompletionFlag();
#endif
    std::cout << "Independent command transport checks: " << checks << ", failures: " << failures << '\n';
    return failures == 0u ? 0 : 1;
}
