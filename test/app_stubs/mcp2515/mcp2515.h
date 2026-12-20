#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>
#include "hardware/spi.h"
#include "hardware/gpio.h"
#include "config/dcm120_config.h"
#include "mcp2515/can.h"
enum CAN_SPEED { CAN_1000KBPS, CAN_500KBPS };
enum CAN_CLOCK { MCP_8MHZ };
namespace FakeCan
{
    inline unsigned int resets = 0;
    inline unsigned int reads = 0;
    inline unsigned int sends = 0;
    inline int sendError = 0;
    inline int resetError = 0;
    inline int bitrateError = 0;
    inline CAN_SPEED selectedBitrate = CAN_1000KBPS;
    inline CAN_CLOCK selectedClock = MCP_8MHZ;
    inline int modeError = 0;
    inline bool receiveInterruptEnabled = false;
    inline bool receiveInterruptSetupSucceeds = true;
    inline bool resetSawNeutral = true;
    inline std::vector<int> stages;
    inline std::vector<can_frame> incoming;
    inline std::vector<int> receiveErrors;
    inline std::size_t nextFrame = 0;
    inline can_frame transmitted{};
    inline std::vector<can_frame> transmittedFrames;
    inline std::uint8_t transmitControl[3]{};
    inline bool commandAutoComplete = true;
    inline bool udsAutoComplete = true;
    inline bool tx1Completed = false;
    inline bool tx2Completed = false;
    inline bool cancelStaysPending = false;
    inline unsigned int commandTransmitCancels = 0u;

    inline void completeCommandTransmit()
    {
        transmitControl[2] = 0u;
        tx2Completed = true;
    }
}
class MCP2515
{
public:
    enum TXBn { TXB0, TXB1, TXB2 };
    enum ERROR { ERROR_OK, ERROR_FAIL, ERROR_ALLTXBUSY, ERROR_FAILINIT,
        ERROR_FAILTX, ERROR_NOMSG };
    MCP2515() = default;
    MCP2515(spi_inst_t *, std::uint8_t, std::uint8_t, std::uint8_t,
        std::uint8_t, std::uint32_t)
    {
    }
    ERROR reset()
    {
        ++FakeCan::resets;
        FakeCan::receiveInterruptEnabled = false;
        FakeCan::stages.push_back(1);
        FakeCan::resetSawNeutral = FakeCan::resetSawNeutral &&
            FakeHardware::levels[7][0] == 1500u;
        return static_cast<ERROR>(FakeCan::resetError);
    }
    ERROR setBitrate(CAN_SPEED bitrate, CAN_CLOCK clock)
    {
        FakeCan::selectedBitrate = bitrate;
        FakeCan::selectedClock = clock;
        FakeCan::stages.push_back(2);
        return static_cast<ERROR>(FakeCan::bitrateError);
    }
    ERROR setNormalMode()
    {
        FakeCan::stages.push_back(3);
        return static_cast<ERROR>(FakeCan::modeError);
    }
    ERROR readMessage(can_frame *frame)
    {
        ++FakeCan::reads;
        if (FakeCan::nextFrame == FakeCan::incoming.size())
        {
            return ERROR_NOMSG;
        }
        *frame = FakeCan::incoming[FakeCan::nextFrame];
        return static_cast<ERROR>(FakeCan::receiveErrors[FakeCan::nextFrame++]);
    }
    bool enableReceiveInterrupts()
    {
        FakeCan::receiveInterruptEnabled = FakeCan::receiveInterruptSetupSucceeds;
        FakeHardware::gpioReadOverride = [](uint pin)
        {
            if (pin == DCM120Config::Pins::CanInterrupt && FakeCan::receiveInterruptEnabled &&
                FakeCan::nextFrame < FakeCan::incoming.size())
            {
                return false;
            }
            return FakeHardware::gpioLevels[pin];
        };
        return FakeCan::receiveInterruptEnabled;
    }
    ERROR sendMessage(const can_frame *frame)
    {
        ++FakeCan::sends;
        FakeCan::transmitted = *frame;
        FakeCan::transmittedFrames.push_back(*frame);
        return static_cast<ERROR>(FakeCan::sendError);
    }
    ERROR sendMessage(TXBn buffer, const can_frame *frame)
    {
        const ERROR result = sendMessage(frame);
        if (buffer == TXB1 && result == ERROR_OK)
        {
            FakeCan::tx1Completed = FakeCan::udsAutoComplete;
            FakeCan::transmitControl[TXB1] = FakeCan::udsAutoComplete ? 0u : 0x08u;
        }
        if (buffer == TXB2 && result == ERROR_OK)
        {
            FakeCan::transmitControl[TXB2] = FakeCan::commandAutoComplete ? 0u : 0x08u;
            FakeCan::tx2Completed = FakeCan::commandAutoComplete;
        }
        return result;
    }
    std::uint8_t readTransmitControl(TXBn buffer)
    {
        return FakeCan::transmitControl[buffer];
    }
    void clearTransmitBuffer1Interrupt() { FakeCan::tx1Completed = false; }
    bool transmitBuffer1Completed() { return FakeCan::tx1Completed; }
    void clearTransmitBuffer2Interrupt() { FakeCan::tx2Completed = false; }
    bool transmitBuffer2Completed() { return FakeCan::tx2Completed; }
    void cancelTransmit(TXBn buffer)
    {
        if (buffer == TXB2)
        {
            ++FakeCan::commandTransmitCancels;
        }
        if (!FakeCan::cancelStaysPending)
        {
            FakeCan::transmitControl[buffer] &= static_cast<std::uint8_t>(~0x08u);
        }
    }
};
