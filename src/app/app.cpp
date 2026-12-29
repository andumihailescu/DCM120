#include "app/app.h"

#include "config/dcm120_config.h"
#include "config/persistent_data_keys.h"
#include "app/can_commands.h"
#include "app/can_protocol.h"
#include "hardware/spi.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "pico/time.h"

namespace
{
    constexpr uint CanInterruptPin = DCM120Config::Pins::CanInterrupt;
    constexpr uint32_t NeutralSettlingUs = DCM120Config::RcPwm::FramePeriodUs +
        DCM120Config::RcPwm::NeutralPulseUs;
    volatile bool canReceiveRequested = false;

    void onCanReceiveInterrupt()
    {
        if ((gpio_get_irq_event_mask(CanInterruptPin) & GPIO_IRQ_EDGE_FALL) != 0u)
        {
            gpio_acknowledge_irq(CanInterruptPin, GPIO_IRQ_EDGE_FALL);
            canReceiveRequested = true;
        }
    }

    void initCanReceiveInterrupt()
    {
        static bool handlerRegistered = false;
        gpio_set_irq_enabled(CanInterruptPin, GPIO_IRQ_EDGE_FALL, false);
        gpio_init(CanInterruptPin);
        gpio_set_dir(CanInterruptPin, GPIO_IN);
        gpio_pull_up(CanInterruptPin);
        gpio_acknowledge_irq(CanInterruptPin, GPIO_IRQ_EDGE_FALL);
        canReceiveRequested = false;
        if (!handlerRegistered)
        {
            gpio_add_raw_irq_handler(CanInterruptPin, onCanReceiveInterrupt);
            handlerRegistered = true;
        }
        gpio_set_irq_enabled(CanInterruptPin, GPIO_IRQ_EDGE_FALL, true);
        irq_set_enabled(IO_IRQ_BANK0, true);
    }

    bool canReceiveWorkPending()
    {
        const uint32_t state = save_and_disable_interrupts();
        const bool requested = canReceiveRequested;
        canReceiveRequested = false;
        restore_interrupts(state);
        // INT can already be low at startup or stay low across a bounded batch.
        return requested || !gpio_get(CanInterruptPin);
    }
}

App::App()
    : can(
          spi0,
          static_cast<uint8_t>(DCM120Config::Pins::CanCs),
          static_cast<uint8_t>(DCM120Config::Pins::CanTx),
          static_cast<uint8_t>(DCM120Config::Pins::CanRx),
          static_cast<uint8_t>(DCM120Config::Pins::CanSck),
          DCM120Config::Can::SpiClockHz)
{
}

bool App::init()
{
    initialized = false;
    nvmWriteInhibited = false;
    nvmWriteFinished = false;
    neutralTracked = false;
    throttleInput = {};
    escPowerButton.init(
        DCM120Config::Pins::EscRelay,
        DCM120Config::EscRelay::Enabled,
        DCM120Config::EscRelay::ActiveHigh,
        DCM120Config::EscRelay::StartPressUs,
        DCM120Config::EscRelay::StopPressUs,
        NeutralSettlingUs);
    // Establish a neutral drive mode before resetting/enabling the optional
    // CAN controller. Its constructor only prepares the SPI GPIO peripheral.
    if (!drive.init(
            DCM120Config::Pins::EscOutput,
            DCM120Config::Pins::EscDirection,
            DCM120Config::RcPwm::MinimumPulseUs,
            DCM120Config::RcPwm::NeutralPulseUs,
            DCM120Config::RcPwm::MaximumPulseUs,
            DCM120Config::RcPwm::FramePeriodUs,
            DriveModePolicy::InitialMode))
    {
        return false;
    }

    initCanReceiveInterrupt();
    canReady = can.init();
    commandTransport.reset(can);
    const UdsDiagnosticServer::NvmWriteAccess inhibit{
        this,
        [](void *context) { return static_cast<App *>(context)->acquireNvmWriteInhibit(); },
        [](void *context) { static_cast<App *>(context)->nvmWriteFinished = true; },
        [](void *context, NvmStore::Key key, const uint8_t *data, size_t size) {
            return static_cast<App *>(context)->writePersistentData(key, data, size);
        },
    };
    static_cast<void>(diagnosticServer.init(can, inhibit));
    lastCanInitAttemptUs = time_us_32();
    initialized = true;
    return true;
}

void App::updateThrottle(uint64_t nowUs)
{
    const bool driveEnabled =
        drive.mode() != DriveMode::Neutral && !drive.transitionInProgress() &&
        !escPowerButton.busy() && !nvmWriteInhibited && !diagnosticServer.hardResetPending();
    const bool modeMatches = cyclicRequestedMode == drive.mode();
    const auto pulseUs = throttleInput.profiledPulseUs(nowUs, driveEnabled, modeMatches);
    drive.setThrottleRequestUs(pulseUs, static_cast<uint32_t>(nowUs));
    if (driveEnabled && drive.throttlePulseUs() > DCM120Config::RcPwm::NeutralPulseUs)
    {
        throttleInput.observePositiveOutput();
    }
}

void App::update()
{
    // Apply expiry before servicing any work that can delay the loop.
    updateThrottle(time_us_64());
    trackSettledNeutral();

    const bool receiveDrained = serviceCan();
    serviceCommandTransport();
    serviceDiagnostics(receiveDrained);
    // Process all received commands while the relay is still busy, including
    // at its release boundary, so a same-batch drive request stays inhibited.
    const bool relayWasBusy = escPowerButton.busy();
    escPowerButton.update(time_us_32());
    if (relayWasBusy && !escPowerButton.busy())
    {
        // A request received during the inhibit may still be waiting for its ACK.
        commandTransport.discardPendingNonStop(can);
    }
}

bool App::hardResetReady() const
{
    return diagnosticServer.hardResetReady() && !escPowerButton.busy() && !commandTransport.stopPending();
}

void App::serviceDiagnostics(bool receiveDrained)
{
    const bool resetWasPending = diagnosticServer.hardResetPending();
    diagnosticServer.update(receiveDrained, initialized && !nvmWriteInhibited &&
        !commandTransport.stopPending() && hasSettledNeutral());
    if (resetWasPending != diagnosticServer.hardResetPending())
    {
        throttleInput = {};
        if (!commandTransport.stopPending())
        {
            commandTransport.reset(can);
        }
    }
}

void App::setDriveMode(DriveMode mode)
{
    if (escPowerButton.busy() || nvmWriteInhibited || diagnosticServer.hardResetPending())
    {
        return;
    }
    const DriveMode previousMode = drive.mode();
    drive.setMode(mode);
    if (drive.mode() != previousMode)
    {
        throttleInput.clearProfileOutput();
    }
    if (drive.mode() != DriveMode::Neutral)
    {
        neutralTracked = false;
    }
}

bool App::requestEscPowerButton(EscPowerButtonAction action)
{
    if (!initialized || (action == EscPowerButtonAction::Start &&
        (nvmWriteInhibited || diagnosticServer.hardResetPending())))
    {
        return false;
    }
    // STOP always removes the drive request, including when duplicate, busy
    // or disabled relay configuration prevents another physical button press.
    if (action == EscPowerButtonAction::Stop)
    {
        throttleInput.clearProfileOutput();
        diagnosticServer.cancelPendingVinWrite();
        drive.setMode(DriveMode::Neutral);
    }
    if (action == EscPowerButtonAction::Start &&
        (drive.mode() != DriveMode::Neutral || drive.transitionInProgress()))
    {
        return false;
    }
    if (!escPowerButton.canRequest(action))
    {
        return false;
    }
    // STOP may be requested while driving; remove torque before the timed
    // neutral settling period starts. Never restore the previous drive mode.
    drive.setMode(DriveMode::Neutral);
    // Timestamp only after the neutral compare write. A whole PWM period plus
    // neutral pulse width allows a fresh neutral pulse to finish before press.
    return escPowerButton.request(action, time_us_32());
}

void App::trackSettledNeutral()
{
    if (drive.mode() != DriveMode::Neutral || drive.transitionInProgress() ||
        drive.throttlePulseUs() != DCM120Config::RcPwm::NeutralPulseUs || escPowerButton.busy())
    {
        neutralTracked = false;
    }
    else if (!neutralTracked)
    {
        neutralSinceUs = time_us_64();
        neutralTracked = true;
    }
}

bool App::hasSettledNeutral()
{
    trackSettledNeutral();
    return neutralTracked && time_us_64() - neutralSinceUs >= NeutralSettlingUs;
}

bool App::acquireNvmWriteInhibit()
{
    if (!initialized || nvmWriteInhibited || diagnosticServer.hardResetPending() ||
        commandTransport.stopPending() || !hasSettledNeutral())
    {
        return false;
    }
    nvmWriteInhibited = true;
    nvmWriteFinished = false;
    // The controller can queue axes while flash suspends foreground service.
    throttleInput = {};
    commandTransport.reset(can);
    return true;
}

void App::releaseNvmWriteInhibitAfterCanDrain()
{
    if (nvmWriteFinished)
    {
        // Discard any command assembled during the inhibited interval.
        if (!commandTransport.stopPending())
        {
            commandTransport.reset(can);
        }
        nvmWriteFinished = false;
        nvmWriteInhibited = false;
    }
}

NvmStore::WriteResult App::writePersistentData(NvmStore::Key key, const uint8_t *data, size_t size)
{
    if (!nvmWriteInhibited || nvmWriteFinished)
    {
        return NvmStore::WriteResult::FlashFailure;
    }
    return DcmPersistentData::Store.write(key, data, size);
}

DriveMode App::driveMode() const
{
    return drive.mode();
}

void App::setMotorDirection(MotorDirection direction)
{
    if (direction == MotorDirection::Reverse)
    {
        setDriveMode(DriveMode::Reverse);
    }
    else
    {
        setDriveMode(DriveMode::Forward);
    }
}

MotorDirection App::motorDirection() const
{
    return drive.direction();
}

void App::serviceCommandTransport()
{
    commandTransport.update(time_us_32(), can);
    const uint8_t *request = nullptr;
    uint8_t length = 0u;
    if (commandTransport.takeRequest(request, length))
    {
        const uint8_t command = request[0];
        const DCMCommandDispatcher::CommandStatus status =
            DCMCommandDispatcher::dispatchMessage(request, length, *this);
        const uint8_t response[] = {command, static_cast<uint8_t>(status)};
        static_cast<void>(commandTransport.beginResponse(response, sizeof(response), time_us_32()));
    }
}

bool App::serviceCan()
{
    if (!canReady)
    {
        // A controller reset is synchronous and includes the MCP2515 startup
        // delay. Never add that latency while a non-neutral throttle command
        // is active; local failsafe behavior has priority over CAN recovery.
        if (escPowerButton.busy() || drive.throttlePulseUs() !=
            DCM120Config::RcPwm::NeutralPulseUs)
        {
            return false;
        }

        const uint32_t nowUs = time_us_32();

        if (nowUs - lastCanInitAttemptUs >=
            DCM120Config::Can::RetryIntervalUs)
        {
            canReady = can.init();
            lastCanInitAttemptUs = time_us_32();
        }

        return false;
    }

    if (!canReceiveWorkPending())
    {
        releaseNvmWriteInhibitAfterCanDrain();
        return true;
    }

    can_frame frame{};

    for (uint8_t index = 0;
         index < DCM120Config::Can::FramesPerUpdate;
         ++index)
    {
        if (!can.tryReceive(frame))
        {
            if (can.lastError() == MCP2515::ERROR_NOMSG)
            {
                releaseNvmWriteInhibitAfterCanDrain();
                return true;
            }

            // A malformed frame is discarded by the driver. Continue so a
            // valid frame in the other MCP2515 receive buffer is still read.
            continue;
        }

        if (frame.can_id == DCMProtocol::ControlAxesCanId && frame.can_dlc == DCMProtocol::ControlAxesDlc)
        {
            if (!nvmWriteInhibited && !diagnosticServer.hardResetPending())
            {
                const uint8_t modeByte = frame.data[DCMProtocol::RequestedDriveModeByte];
                const uint64_t nowUs = time_us_64();
                if (modeByte <= static_cast<uint8_t>(DCMProtocol::WireDriveMode::Reverse) &&
                    throttleInput.receive(frame.data[DCMProtocol::ThrottleByte],
                        frame.data[DCMProtocol::BrakeByte], nowUs, frame.data[DCMProtocol::ProfileByte]))
                {
                    cyclicRequestedMode = DCMProtocol::decodeDriveMode(modeByte);
                    if (cyclicRequestedMode != drive.mode() && !drive.transitionInProgress())
                    {
                        updateThrottle(nowUs);
                    }
                }
            }
        }
        else if (frame.can_id == DCMProtocol::UdsRequestCanId)
        {
            diagnosticServer.receive(frame);
            serviceDiagnostics(false);
        }
        // Only complete, consumed v2 messages enter logical command dispatch.
        else if (frame.can_id == DCMProtocol::CommandCanId &&
            frame.can_dlc > 0u && frame.data[0] == DCMProtocol::CommandTransportMarker)
        {
            const auto priority = commandTransport.receive(frame, time_us_32(), can);
            if (priority != CommandMessageTransport::Priority::None)
            {
                drive.setMode(DriveMode::Neutral);
                if (priority == CommandMessageTransport::Priority::Stop)
                {
                    diagnosticServer.cancelPendingVinWrite();
                }
            }
            serviceCommandTransport();
        }
    }
    return false;
}
