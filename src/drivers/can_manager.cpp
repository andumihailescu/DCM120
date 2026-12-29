#include "drivers/can_manager.h"

#include <cstring>

#include "app/can_protocol.h"

namespace
{
    constexpr uint8_t TransmitRequestMask = 0x08u;
    constexpr uint8_t TransmitAbortOrErrorMask = 0x50u;
}

CANManager::CANManager()
    : m_can()
{
}

CANManager::CANManager(spi_inst_t *spi, uint8_t chip_select_pin, uint8_t mosi_pin, uint8_t miso_pin, uint8_t clock_pin, uint32_t spi_clock_hz)
    : m_can(
          spi,
          chip_select_pin,
          mosi_pin,
          miso_pin,
          clock_pin,
          spi_clock_hz)
{
}

bool CANManager::init()
{
    m_initialized = false;
    m_commandTransmitOwned = false;
    m_udsTransmitOwned = false;

    m_last_error = m_can.reset();
    if (m_last_error != MCP2515::ERROR_OK)
    {
        return false;
    }

    m_last_error = m_can.setBitrate(CAN_500KBPS, MCP_8MHZ);
    if (m_last_error != MCP2515::ERROR_OK)
    {
        return false;
    }

    m_last_error = m_can.setNormalMode();
    if (m_last_error != MCP2515::ERROR_OK)
    {
        return false;
    }

    if (!m_can.enableReceiveInterrupts())
    {
        m_last_error = MCP2515::ERROR_FAILINIT;
        return false;
    }

    m_initialized = true;
    return true;
}

bool CANManager::tryReceive(can_frame &frame)
{
    frame = {};

    if (!m_initialized)
    {
        m_last_error = MCP2515::ERROR_FAILINIT;
        return false;
    }

    m_last_error = m_can.readMessage(&frame);
    return m_last_error == MCP2515::ERROR_OK;
}

bool CANManager::sendFrame(canid_t can_id, const uint8_t *data, uint8_t length)
{
    if (length > CAN_MAX_DLEN ||
        (data == nullptr && length != 0u) ||
        !isValidTransmitId(can_id))
    {
        m_last_error = MCP2515::ERROR_FAILTX;
        return false;
    }

    if (!m_initialized)
    {
        m_last_error = MCP2515::ERROR_FAILINIT;
        return false;
    }

    can_frame frame{};
    frame.can_id = can_id;
    frame.can_dlc = length;

    if (length != 0u)
    {
        std::memcpy(frame.data, data, length);
    }

    // Reserve TXB2 for the independently paced command transport.
    constexpr MCP2515::TXBn legacyBuffers[] = {MCP2515::TXB0, MCP2515::TXB1};
    m_last_error = MCP2515::ERROR_ALLTXBUSY;
    for (MCP2515::TXBn buffer : legacyBuffers)
    {
        if (buffer == MCP2515::TXB1 && m_udsTransmitOwned)
        {
            continue;
        }
        if ((m_can.readTransmitControl(buffer) & TransmitRequestMask) == 0u)
        {
            m_last_error = m_can.sendMessage(buffer, &frame);
            break;
        }
    }
    return m_last_error == MCP2515::ERROR_OK;
}

bool CANManager::sendCommandTransportFrame(const uint8_t *data, uint8_t length)
{
    if (!m_initialized)
    {
        m_last_error = MCP2515::ERROR_FAILINIT;
        return false;
    }
    if (data == nullptr || length == 0u || length > CAN_MAX_DLEN)
    {
        m_last_error = MCP2515::ERROR_FAILTX;
        return false;
    }
    if (m_commandTransmitOwned ||
        (m_can.readTransmitControl(MCP2515::TXB2) & TransmitRequestMask) != 0u)
    {
        m_last_error = MCP2515::ERROR_ALLTXBUSY;
        return false;
    }
    can_frame frame{};
    frame.can_id = DCMProtocol::ResponseCanId;
    frame.can_dlc = length;
    std::memcpy(frame.data, data, length);
    m_can.clearTransmitBuffer2Interrupt();
    if (m_can.transmitBuffer2Completed())
    {
        m_last_error = MCP2515::ERROR_FAILTX;
        return false;
    }
    // A failed driver return can still leave a hardware transmission pending.
    m_commandTransmitOwned = true;
    m_last_error = m_can.sendMessage(MCP2515::TXB2, &frame);
    return m_last_error == MCP2515::ERROR_OK;
}

CANManager::CommandTransmitStatus CANManager::commandTransmitStatus()
{
    if (!m_initialized || !m_commandTransmitOwned)
    {
        return CommandTransmitStatus::Idle;
    }
    const uint8_t control = m_can.readTransmitControl(MCP2515::TXB2);
    // ABTF/TXERR are failures; arbitration loss alone may retry normally.
    if ((control & TransmitAbortOrErrorMask) != 0u)
    {
        return CommandTransmitStatus::Failed;
    }
    if ((control & TransmitRequestMask) != 0u)
    {
        return CommandTransmitStatus::Pending;
    }
    // An idle buffer can also result from an abort or a missed submission.
    if (!m_can.transmitBuffer2Completed())
    {
        return CommandTransmitStatus::Failed;
    }
    m_commandTransmitOwned = false;
    return CommandTransmitStatus::Complete;
}

bool CANManager::cancelCommandTransmit()
{
    if (!m_initialized)
    {
        m_commandTransmitOwned = false;
        return true;
    }
    m_can.cancelTransmit(MCP2515::TXB2);
    if ((m_can.readTransmitControl(MCP2515::TXB2) & TransmitRequestMask) != 0u)
    {
        return false;
    }
    m_commandTransmitOwned = false;
    return true;
}

bool CANManager::sendUdsFrame(const uint8_t *data, uint8_t length)
{
    if (!m_initialized)
    {
        m_last_error = MCP2515::ERROR_FAILINIT;
        return false;
    }
    if (data == nullptr || length == 0u || length > CAN_MAX_DLEN)
    {
        m_last_error = MCP2515::ERROR_FAILTX;
        return false;
    }
    if (m_udsTransmitOwned ||
        (m_can.readTransmitControl(MCP2515::TXB1) & TransmitRequestMask) != 0u)
    {
        m_last_error = MCP2515::ERROR_ALLTXBUSY;
        return false;
    }
    can_frame frame{};
    frame.can_id = DCMProtocol::UdsResponseCanId;
    frame.can_dlc = length;
    std::memcpy(frame.data, data, length);
    m_can.clearTransmitBuffer1Interrupt();
    if (m_can.transmitBuffer1Completed())
    {
        m_last_error = MCP2515::ERROR_FAILTX;
        return false;
    }
    // Claim before queueing: even a failed driver return may leave TX pending.
    m_udsTransmitOwned = true;
    m_last_error = m_can.sendMessage(MCP2515::TXB1, &frame);
    return m_last_error == MCP2515::ERROR_OK;
}

CANManager::UdsTransmitStatus CANManager::udsTransmitStatus()
{
    if (!m_initialized || !m_udsTransmitOwned)
    {
        return UdsTransmitStatus::Idle;
    }
    const uint8_t control = m_can.readTransmitControl(MCP2515::TXB1);
    if ((control & TransmitAbortOrErrorMask) != 0u)
    {
        return UdsTransmitStatus::Failed;
    }
    if ((control & TransmitRequestMask) != 0u)
    {
        return UdsTransmitStatus::Pending;
    }
    if (!m_can.transmitBuffer1Completed())
    {
        return UdsTransmitStatus::Failed;
    }
    m_udsTransmitOwned = false;
    return UdsTransmitStatus::Complete;
}

bool CANManager::cancelUdsTransmit()
{
    if (!m_udsTransmitOwned)
    {
        return true;
    }
    if (!m_initialized)
    {
        m_udsTransmitOwned = false;
        return true;
    }
    m_can.cancelTransmit(MCP2515::TXB1);
    if ((m_can.readTransmitControl(MCP2515::TXB1) & TransmitRequestMask) != 0u)
    {
        return false;
    }
    m_udsTransmitOwned = false;
    return true;
}

bool CANManager::isInitialized() const
{
    return m_initialized;
}

MCP2515::ERROR CANManager::lastError() const
{
    return m_last_error;
}

bool CANManager::isValidTransmitId(canid_t can_id)
{
    if ((can_id & CAN_ERR_FLAG) != 0u)
    {
        return false;
    }

    if ((can_id & CAN_EFF_FLAG) != 0u)
    {
        constexpr canid_t allowed_bits =
            CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_EFF_MASK;
        return (can_id & ~allowed_bits) == 0u;
    }

    constexpr canid_t allowed_bits = CAN_RTR_FLAG | CAN_SFF_MASK;
    return (can_id & ~allowed_bits) == 0u;
}
