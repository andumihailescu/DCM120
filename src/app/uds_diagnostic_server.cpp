#include "app/uds_diagnostic_server.h"

#include <array>
#include <cstring>

#include "app/can_protocol.h"
#include "config/persistent_data_keys.h"
#include "config/dcm120_config.h"
#include "iso14229.h"
#include "pico/time.h"

namespace
{
    constexpr size_t TransmitQueueCapacity = 4u;
    constexpr uint32_t TransmitTimeoutUs = 100000u;
    constexpr uint32_t VinPendingTimeoutUs = 250000u;
    constexpr uint8_t EcuReset = 0x11u;
    constexpr uint8_t EcuResetPositiveResponse = 0x51u;
    constexpr uint8_t HardReset = 0x01u;
    constexpr uint8_t SuppressedHardReset = 0x81u;
    constexpr uint8_t ReadDataByIdentifier = 0x22u;
    constexpr uint8_t WriteDataByIdentifier = 0x2Eu;
    constexpr uint16_t SoftwareVersionDid = 0xF151u;
    constexpr uint16_t DiagnosticSessionDid = 0xF186u;
    constexpr uint16_t VinLength = static_cast<uint16_t>(DcmPersistentData::VinSize);
    constexpr uint16_t SoftwareVersionLength = 5u;
    constexpr std::array<uint8_t, SoftwareVersionLength> SoftwareVersion{
        DCM120Config::SoftwareVersion::Major, DCM120Config::SoftwareVersion::Minor,
        DCM120Config::SoftwareVersion::Patch, DCM120Config::SoftwareVersion::IsoWeek,
        DCM120Config::SoftwareVersion::IsoYearShort};

    bool isSupportedService(uint8_t service)
    {
        return service == 0x10u || service == EcuReset || service == 0x3Eu ||
            service == ReadDataByIdentifier || service == WriteDataByIdentifier;
    }

    struct QueuedFrame
    {
        std::array<uint8_t, CAN_MAX_DLEN> data{};
        uint8_t length = 0u;
    };

    enum class HardResetState { Idle, AwaitingResponse, Ready };

    struct DiagnosticRuntime
    {
        UDSServer_t server{};
        UDSTpISOTpC_t transport{};
        UDSErr_t (*receiveUpstream)(UDSTp_t *, uint8_t *, size_t, size_t *, UDSSDU_t *) = nullptr;
        UDSErr_t (*sendUpstream)(UDSTp_t *, const uint8_t *, size_t, const UDSSDU_t *) = nullptr;
        std::array<QueuedFrame, TransmitQueueCapacity> queue{};
        std::array<uint8_t, VinLength> vin{};
        UdsDiagnosticServer::NvmWriteAccess nvmAccess{};
        uint32_t vinWriteStartedUs = 0u;
        bool vinWritePending = false;
        bool vinPendingReplySent = false;
        bool vinWriteCancelled = false;
        bool vinFlashWorkAllowed = false;
        bool hardResetAllowed = false;
        HardResetState hardResetState = HardResetState::Idle;
        CANManager *can = nullptr;
        size_t head = 0u;
        size_t count = 0u;
        uint32_t oldestFrameUs = 0u;
        uint32_t failures = 0u;
        bool awaitingTransmit = false;
        bool cancelling = false;
        bool initialized = false;
    };

    DiagnosticRuntime runtime{};

    void cancelUnconfirmedHardReset()
    {
        if (runtime.hardResetState == HardResetState::AwaitingResponse)
        {
            runtime.hardResetState = HardResetState::Idle;
            runtime.server.ecuResetScheduled = 0u;
            runtime.server.notReadyToReceive = false;
        }
    }

    void finishVinWrite()
    {
        if (runtime.vinWritePending)
        {
            runtime.vinWritePending = false;
            runtime.vinPendingReplySent = false;
            runtime.nvmAccess.release(runtime.nvmAccess.context);
        }
    }

    UDSErr_t readIdentifier(UDSServer_t *server, const UDSRDBIArgs_t &args)
    {
        // This profile accepts one DID per request.
        if (server->r.recv_len != 3u)
        {
            return UDS_NRC_IncorrectMessageLengthOrInvalidFormat;
        }
        switch (args.dataId)
        {
        case DcmPersistentData::VinDid:
            return static_cast<UDSErr_t>(args.copy(server, runtime.vin.data(), VinLength));
        case SoftwareVersionDid:
            if (server->sessionType != UDS_LEV_DS_EXTDS)
            {
                return UDS_NRC_RequestOutOfRange;
            }
            return static_cast<UDSErr_t>(args.copy(server, SoftwareVersion.data(), SoftwareVersionLength));
        case DiagnosticSessionDid:
            return static_cast<UDSErr_t>(args.copy(server, &server->sessionType, 1u));
        default:
            return UDS_NRC_GeneralReject;
        }
    }

    bool isVinCharacter(uint8_t byte)
    {
        const bool digit = byte >= '0' && byte <= '9';
        const bool letter = byte >= 'A' && byte <= 'Z' &&
            byte != 'I' && byte != 'O' && byte != 'Q';
        return digit || letter;
    }

    UDSErr_t writeIdentifier(uint8_t sessionType, const UDSWDBIArgs_t &args)
    {
        if (args.dataId == SoftwareVersionDid || args.dataId == DiagnosticSessionDid)
        {
            return UDS_NRC_RequestOutOfRange;
        }
        if (args.dataId != DcmPersistentData::VinDid)
        {
            return UDS_NRC_GeneralReject;
        }
        if (args.len != VinLength)
        {
            return UDS_NRC_IncorrectMessageLengthOrInvalidFormat;
        }
        if (sessionType != UDS_LEV_DS_EXTDS)
        {
            // A request awaiting flash work is evaluated again after session expiry.
            finishVinWrite();
            return UDS_NRC_RequestOutOfRange;
        }
        for (size_t index = 0u; index < VinLength; ++index)
        {
            if (!isVinCharacter(args.data[index]))
            {
                return UDS_NRC_RequestOutOfRange;
            }
        }
        if (!runtime.vinWritePending)
        {
            const auto &access = runtime.nvmAccess;
            if (access.acquire == nullptr || access.release == nullptr || access.write == nullptr ||
                !access.acquire(access.context))
            {
                return UDS_NRC_ConditionsNotCorrect;
            }
            runtime.vinWritePending = true;
            runtime.vinWriteCancelled = false;
            runtime.vinWriteStartedUs = time_us_32();
        }
        if (runtime.vinWriteCancelled)
        {
            finishVinWrite();
            return UDS_NRC_ConditionsNotCorrect;
        }
        // The library re-evaluates the request after a pending response.
        // Do not interrupt XIP until the NRC 78 has completed CAN transmission.
        if (!runtime.vinPendingReplySent || !runtime.vinFlashWorkAllowed)
        {
            if (time_us_32() - runtime.vinWriteStartedUs >= VinPendingTimeoutUs)
            {
                finishVinWrite();
                return UDS_NRC_GeneralProgrammingFailure;
            }
            return UDS_NRC_RequestCorrectlyReceived_ResponsePending;
        }
        const auto &access = runtime.nvmAccess;
        const bool stored = access.write(access.context, DcmPersistentData::VinKey, args.data, args.len)
            == NvmStore::WriteResult::Stored;
        if (stored)
        {
            std::memcpy(runtime.vin.data(), args.data, runtime.vin.size());
        }
        finishVinWrite();
        return stored ? UDS_OK : UDS_NRC_GeneralProgrammingFailure;
    }

    UDSErr_t onDiagnosticEvent(UDSServer_t *server, UDSEvent_t event, void *argument)
    {
        if (event == UDS_EVT_DiagSessCtrl)
        {
            // The upstream handler checks only the minimum session request length.
            if (server->r.recv_len != 2u)
            {
                return UDS_NRC_IncorrectMessageLengthOrInvalidFormat;
            }
            if (argument == nullptr)
            {
                return UDS_NRC_GeneralReject;
            }
            auto *args = static_cast<UDSDiagSessCtrlArgs_t *>(argument);
            if (args->type != UDS_LEV_DS_DS && args->type != UDS_LEV_DS_EXTDS)
            {
                return UDS_NRC_SubFunctionNotSupported;
            }
            args->p2_ms = 50u;
            args->p2_star_ms = 5000u;
            return UDS_OK;
        }
        if (event == UDS_EVT_ReadDataByIdent && argument != nullptr)
        {
            return readIdentifier(server, *static_cast<const UDSRDBIArgs_t *>(argument));
        }
        if (event == UDS_EVT_EcuReset)
        {
            if (server->r.recv_len != 2u)
            {
                return UDS_NRC_IncorrectMessageLengthOrInvalidFormat;
            }
            // Validate the raw subfunction. The library masks off bit 6 as well as bit 7.
            const uint8_t subfunction = server->r.recv_buf[1];
            if (subfunction != HardReset && subfunction != SuppressedHardReset)
            {
                return UDS_NRC_SubFunctionNotSupported;
            }
            if (server->sessionType != UDS_LEV_DS_EXTDS)
            {
                return UDS_NRC_ServiceNotSupportedInActiveSession;
            }
            if (!runtime.hardResetAllowed || runtime.vinWritePending || runtime.cancelling || runtime.count != 0u ||
                runtime.transport.phys_link.send_status == ISOTP_SEND_STATUS_INPROGRESS)
            {
                return UDS_NRC_ConditionsNotCorrect;
            }
            runtime.hardResetState = subfunction == HardReset ? HardResetState::AwaitingResponse :
                HardResetState::Ready;
            return UDS_OK;
        }
        if (event == UDS_EVT_WriteDataByIdent && argument != nullptr)
        {
            return writeIdentifier(server->sessionType, *static_cast<const UDSWDBIArgs_t *>(argument));
        }
        if (event == UDS_EVT_SessionTimeout || event == UDS_EVT_Err)
        {
            return UDS_OK;
        }
        // No security, programming or actuator service callbacks.
        return UDS_NRC_GeneralReject;
    }

    UDSErr_t receiveAllowedDiagnosticRequest(
        UDSTp_t *transport, uint8_t *data, size_t capacity,
        size_t *receivedLength, UDSSDU_t *information)
    {
        const UDSErr_t result = runtime.receiveUpstream(
            transport, data, capacity, receivedLength, information);
        if (result == UDS_OK && *receivedLength > 0u && !isSupportedService(data[0]))
        {
            // Gate complete PDUs before ANY unsupported upstream handler.
            // In the pinned library a null callback constructs NRC11 before
            // dispatch (including the defective 0x38 handler, DCM-FND-010).
            // Restore the allowlist callback immediately after this poll.
            runtime.server.fn = nullptr;
        }
        return result;
    }

    UDSErr_t sendDiagnosticResponse(
        UDSTp_t *transport, const uint8_t *data, size_t length, const UDSSDU_t *information)
    {
        // Keep the upstream pre-dispatch guard, but use the DCM120 reject code.
        if (length == 3u && data[0] == 0x7Fu && !isSupportedService(data[1]) &&
            data[2] == UDS_NRC_ServiceNotSupported)
        {
            const uint8_t rejection[] = {data[0], data[1], UDS_NRC_GeneralReject};
            return runtime.sendUpstream(transport, rejection, sizeof(rejection), information);
        }
        const UDSErr_t result = runtime.sendUpstream(transport, data, length, information);
        if (result != UDS_OK && length == 2u && data[0] == EcuResetPositiveResponse && data[1] == HardReset)
        {
            cancelUnconfirmedHardReset();
        }
        return result;
    }

    bool initializeTransport()
    {
        const UDSErr_t result = UDSServerTpISOTpCInit(
            &runtime.transport, DCMProtocol::UdsRequestCanId,
            DCMProtocol::UdsResponseCanId, UDS_TP_NOOP_ADDR);
        runtime.transport.phys_link.user_send_can_arg = &runtime;
        runtime.transport.func_link.user_send_can_arg = &runtime;
        runtime.receiveUpstream = runtime.transport.hdl.recv;
        runtime.sendUpstream = runtime.transport.hdl.send;
        runtime.transport.hdl.recv = receiveAllowedDiagnosticRequest;
        runtime.transport.hdl.send = sendDiagnosticResponse;
        runtime.server.tp = &runtime.transport.hdl;
        return result == UDS_OK;
    }

    void discardFailedTransfer()
    {
        // The callback acknowledges local queue acceptance, not wire delivery.
        // Abort this diagnostic exchange without replay or session rollback.
        runtime.count = 0u;
        runtime.head = 0u;
        runtime.awaitingTransmit = false;
        runtime.server.requestInProgress = false;
        runtime.server.RCRRP = false;
        runtime.server.notReadyToReceive = false;
        runtime.server.r.recv_len = 0u;
        runtime.server.r.send_len = 0u;
        cancelUnconfirmedHardReset();
        finishVinWrite();
        runtime.initialized = initializeTransport();
        runtime.cancelling = false;
    }

    void serviceTransmit()
    {
        if (runtime.cancelling)
        {
            if (runtime.can->cancelUdsTransmit())
            {
                discardFailedTransfer();
            }
            return;
        }
        if (runtime.count == 0u)
        {
            return;
        }
        if (runtime.awaitingTransmit)
        {
            const auto status = runtime.can->udsTransmitStatus();
            if (status == CANManager::UdsTransmitStatus::Complete)
            {
                const QueuedFrame &frame = runtime.queue[runtime.head];
                if (runtime.hardResetState == HardResetState::AwaitingResponse && frame.length == 3u &&
                    frame.data[0] == 0x02u && frame.data[1] == EcuResetPositiveResponse && frame.data[2] == HardReset)
                {
                    runtime.hardResetState = HardResetState::Ready;
                }
                if (runtime.vinWritePending && frame.length == 4u &&
                    frame.data[0] == 0x03u && frame.data[1] == 0x7Fu &&
                    frame.data[2] == WriteDataByIdentifier &&
                    frame.data[3] == UDS_NRC_RequestCorrectlyReceived_ResponsePending)
                {
                    runtime.vinPendingReplySent = true;
                }
                runtime.head = (runtime.head + 1u) % TransmitQueueCapacity;
                --runtime.count;
                runtime.awaitingTransmit = false;
                runtime.oldestFrameUs = time_us_32();
                return;
            }
            if (status == CANManager::UdsTransmitStatus::Failed ||
                status == CANManager::UdsTransmitStatus::Idle)
            {
                runtime.cancelling = true;
            }
        }
        if (time_us_32() - runtime.oldestFrameUs >= TransmitTimeoutUs)
        {
            runtime.cancelling = true;
        }
        if (runtime.cancelling)
        {
            ++runtime.failures;
            // Only the CANManager's UDS-owned TXB1 may be cancelled.
            if (runtime.can->cancelUdsTransmit())
            {
                discardFailedTransfer();
            }
            return;
        }
        if (!runtime.awaitingTransmit)
        {
            const QueuedFrame &frame = runtime.queue[runtime.head];
            if (runtime.can->sendUdsFrame(frame.data.data(), frame.length))
            {
                runtime.awaitingTransmit = true;
            }
            else if (runtime.can->lastError() != MCP2515::ERROR_ALLTXBUSY)
            {
                ++runtime.failures;
                runtime.cancelling = true;
            }
        }
    }
}

extern "C" uint32_t UDSMillis(void)
{
    return static_cast<uint32_t>(time_us_64() / 1000u);
}

extern "C" uint32_t isotp_user_get_us(void)
{
    return time_us_32();
}

extern "C" void isotp_user_debug(const char *, ...)
{
    // Logging is disabled; the main loop and interrupt paths never block on I/O.
}

extern "C" int isotp_user_send_can(
    uint32_t arbitrationId, const uint8_t *data, uint8_t size, void *userData)
{
    if (userData != &runtime || !runtime.initialized || runtime.cancelling ||
        arbitrationId != DCMProtocol::UdsResponseCanId || data == nullptr ||
        size == 0u || size > CAN_MAX_DLEN || runtime.count == TransmitQueueCapacity)
    {
        return ISOTP_RET_ERROR;
    }
    const size_t tail = (runtime.head + runtime.count) % TransmitQueueCapacity;
    QueuedFrame &frame = runtime.queue[tail];
    std::memcpy(frame.data.data(), data, size);
    frame.length = size;
    if (runtime.count == 0u)
    {
        runtime.oldestFrameUs = time_us_32();
    }
    ++runtime.count;
    return ISOTP_RET_OK;
}

bool UdsDiagnosticServer::init(CANManager &can)
{
    return init(can, {});
}

bool UdsDiagnosticServer::init(CANManager &can, NvmWriteAccess access)
{
    controller = &can;
    runtime.initialized = false;
    runtime.can = &can;
    runtime.head = 0u;
    runtime.count = 0u;
    runtime.failures = 0u;
    runtime.nvmAccess = access;
    runtime.vinWritePending = false;
    runtime.vinPendingReplySent = false;
    runtime.hardResetState = HardResetState::Idle;
    if (!DcmPersistentData::Store.read(DcmPersistentData::VinKey, runtime.vin.data(), runtime.vin.size()))
    {
        runtime.vin.fill(0u);
    }
    runtime.awaitingTransmit = false;
    runtime.cancelling = !can.cancelUdsTransmit();
    if (runtime.cancelling || UDSServerInit(&runtime.server) != UDS_OK)
    {
        return false;
    }
    runtime.server.fn = onDiagnosticEvent;
    runtime.initialized = initializeTransport();
    return runtime.initialized;
}

void UdsDiagnosticServer::receive(const can_frame &frame)
{
    if (controller != runtime.can || !runtime.initialized || runtime.cancelling || hardResetPending() ||
        frame.can_id != DCMProtocol::UdsRequestCanId ||
        frame.can_dlc == 0u || frame.can_dlc > CAN_MAX_DLEN)
    {
        return;
    }
    isotp_on_can_message(&runtime.transport.phys_link, frame.data, frame.can_dlc);
}

void UdsDiagnosticServer::cancelPendingVinWrite()
{
    runtime.vinWriteCancelled = runtime.vinWritePending;
}

void UdsDiagnosticServer::update(bool allowVinFlashWork, bool allowHardReset)
{
    if (controller != runtime.can || !runtime.initialized)
    {
        return;
    }
    serviceTransmit();
    // S3 continues while a failed hardware cancellation is quarantined.
    // The send callback rejects work until cancellation has completed.
    runtime.vinFlashWorkAllowed = allowVinFlashWork;
    runtime.hardResetAllowed = allowHardReset;
    UDSServerPoll(&runtime.server);
    runtime.server.fn = onDiagnosticEvent;
    // TXB1 completion, rather than the library's millisecond timer, authorizes reboot.
    runtime.server.ecuResetScheduled = 0u;
    serviceTransmit();
}

bool UdsDiagnosticServer::hardResetPending() const
{
    return controller == runtime.can && runtime.initialized && runtime.hardResetState != HardResetState::Idle;
}

bool UdsDiagnosticServer::hardResetReady() const
{
    return hardResetPending() && runtime.hardResetState == HardResetState::Ready;
}

uint8_t UdsDiagnosticServer::sessionType() const
{
    return runtime.server.sessionType;
}

uint32_t UdsDiagnosticServer::transmitFailureCount() const
{
    return runtime.failures;
}

size_t UdsDiagnosticServer::staticStorageBytes()
{
    return sizeof(runtime);
}
