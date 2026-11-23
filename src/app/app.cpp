#include "app/app.h"

#include "config/dcm120_config.h"
#include "app/can_commands.h"
#include "app/can_protocol.h"
#include "app/throttle_input_validation.h"
#include "hardware/spi.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "pico/time.h"

namespace
{
    constexpr uint CanInterruptPin = DCM120Config::Pins::CanInterrupt;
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
        // The raw handler shares IO_IRQ_BANK0 with the existing PWM callback.
        if (!handlerRegistered)
        {
            gpio_add_raw_irq_handler(CanInterruptPin, onCanReceiveInterrupt);
            handlerRegistered = true;
        }
        gpio_set_irq_enabled(CanInterruptPin, GPIO_IRQ_EDGE_FALL, true);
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
    escPowerButton.init(
        DCM120Config::Pins::EscRelay,
        DCM120Config::EscRelay::Enabled,
        DCM120Config::EscRelay::ActiveHigh,
        DCM120Config::EscRelay::StartPressUs,
        DCM120Config::EscRelay::StopPressUs,
        DCM120Config::RcPwm::FramePeriodUs +
            DCM120Config::RcPwm::NeutralPulseUs);
    pwmTelemetryEnabled = false;
    pwmTelemetryAttempted = false;
    lastPwmTelemetryAttemptUs = 0;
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

    if (!speedInput.init(
            DCM120Config::Pins::SpeedInput,
            DCM120Config::RcPwm::MinimumPulseUs,
            DCM120Config::RcPwm::MaximumPulseUs))
    {
        drive.setMode(DriveMode::Neutral);
        return false;
    }

    initCanReceiveInterrupt();
    canReady = can.init();
    commandTransport.reset(can);
    static_cast<void>(diagnosticServer.init(can));
    lastCanInitAttemptUs = time_us_32();
    initialized = true;
    return true;
}

void App::update()
{
    const PwmInput::Sample input = speedInput.sample(
        DCM120Config::RcPwm::SignalTimeoutUs);
    // Read time after the IRQ-protected snapshot so lastUpdateUs can never be
    // newer than nowUs because of an edge arriving between the two reads.
    const uint32_t nowUs = time_us_32();
    const uint16_t requestedPulseUs =
        ThrottleInputValidation::selectOutputPulse(
            input,
            nowUs,
            DCM120Config::RcPwm::SignalTimeoutUs,
            DCM120Config::RcPwm::NeutralPulseUs);

    drive.setThrottleRequestUs(requestedPulseUs, nowUs);

    serviceCan();
    serviceCommandTransport();
    diagnosticServer.update();
    // Process all received commands while the relay is still busy, including
    // at its release boundary, so a same-batch drive request stays inhibited.
    escPowerButton.update(time_us_32());
    servicePwmTelemetry();
}

void App::setPwmTelemetryEnabled(bool enabled)
{
    // Preserve the last attempt across repeated starts and stop/start toggles.
    pwmTelemetryEnabled = enabled;
}

void App::servicePwmTelemetry()
{
    if (!pwmTelemetryEnabled || !canReady)
    {
        return;
    }

    const uint32_t nowUs = time_us_32();
    if (pwmTelemetryAttempted &&
        nowUs - lastPwmTelemetryAttemptUs < DCM120Config::Can::PwmTelemetryIntervalUs)
    {
        return;
    }

    // Advance even on TX busy/failure; send only the latest value, never backlog.
    pwmTelemetryAttempted = true;
    lastPwmTelemetryAttemptUs = nowUs;
    const uint16_t pulseUs = drive.throttlePulseUs();
    const uint8_t response[DCMProtocol::PwmTelemetryResponseDlc] = {
        static_cast<uint8_t>(DCMProtocol::CommandId::SetPwmTelemetry),
        static_cast<uint8_t>(pulseUs >> 8u),
        static_cast<uint8_t>(pulseUs & 0xFFu),
    };
    // This is the commanded compare setting, not a measured output waveform.
    static_cast<void>(can.sendFrame(
        DCMProtocol::ResponseCanId, response, DCMProtocol::PwmTelemetryResponseDlc));
}

void App::setDriveMode(DriveMode mode)
{
    if (escPowerButton.busy())
    {
        return;
    }
    drive.setMode(mode);
}

bool App::requestEscPowerButton(EscPowerButtonAction action)
{
    if (!initialized)
    {
        return false;
    }
    // STOP always removes the drive request, including when duplicate, busy
    // or disabled relay configuration prevents another physical button press.
    if (action == EscPowerButtonAction::Stop)
    {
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

bool App::sendSoftwareVersionResponse()
{
    const std::array<uint8_t, 5> response = softwareVersionBytes();
    return can.sendFrame(DCMProtocol::ResponseCanId, response.data(), DCMProtocol::SoftwareVersionResponseDlc);
}

std::array<uint8_t, 5> App::softwareVersionBytes() const
{
    return {DCM120Config::SoftwareVersion::Major, DCM120Config::SoftwareVersion::Minor,
        DCM120Config::SoftwareVersion::Patch, DCM120Config::SoftwareVersion::IsoWeek,
        DCM120Config::SoftwareVersion::IsoYearShort};
}

void App::serviceCommandTransport()
{
    commandTransport.update(time_us_32(), can);
    const uint8_t *request = nullptr;
    uint8_t length = 0u;
    if (commandTransport.takeRequest(request, length))
    {
        DCMCommandDispatcher::CommandResponse result{};
        const uint8_t command = request[0];
        const DCMCommandDispatcher::CommandStatus status =
            DCMCommandDispatcher::dispatchMessage(request, length, *this, result);
        std::array<uint8_t, 7> response{};
        response[0] = command;
        response[1] = static_cast<uint8_t>(status);
        for (uint8_t index = 0u; index < result.length; ++index)
        {
            response[2u + index] = result.data[index];
        }
        static_cast<void>(commandTransport.beginResponse(response.data(),
            static_cast<uint8_t>(2u + result.length), time_us_32()));
    }
}

void App::serviceCan()
{
    if (!canReady)
    {
        // A controller reset is synchronous and includes the MCP2515 startup
        // delay. Never add that latency while a non-neutral throttle command
        // is active; local failsafe behavior has priority over CAN recovery.
        if (escPowerButton.busy() || drive.throttlePulseUs() !=
            DCM120Config::RcPwm::NeutralPulseUs)
        {
            return;
        }

        const uint32_t nowUs = time_us_32();

        if (nowUs - lastCanInitAttemptUs >=
            DCM120Config::Can::RetryIntervalUs)
        {
            canReady = can.init();
            lastCanInitAttemptUs = time_us_32();
        }

        return;
    }

    if (!canReceiveWorkPending())
    {
        return;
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
                break;
            }

            // A malformed frame is discarded by the driver. Continue so a
            // valid frame in the other MCP2515 receive buffer is still read.
            continue;
        }

        if (frame.can_id == DCMProtocol::UdsRequestCanId)
        {
            diagnosticServer.receive(frame);
            diagnosticServer.update();
        }
        // Only complete, consumed v2 messages enter logical command dispatch.
        else if (frame.can_id == DCMProtocol::CommandCanId &&
            frame.can_dlc > 0u && frame.data[0] == DCMProtocol::BenchMultiframeMarker)
        {
            commandTransport.receive(frame, time_us_32(), can);
            serviceCommandTransport();
        }
        else
        {
            // A later raw STOP/Neutral must not be undone by an older command
            // still awaiting its final transport ACK transmission completion.
            const bool rawStop = frame.can_id == DCMProtocol::CommandCanId &&
                frame.can_dlc == 1u &&
                frame.data[0] == static_cast<uint8_t>(DCMProtocol::CommandId::StopEsc);
            const bool rawNeutral = frame.can_id == DCMProtocol::CommandCanId &&
                frame.can_dlc == 2u &&
                frame.data[0] == static_cast<uint8_t>(DCMProtocol::CommandId::SetVehicleState) &&
                DCMProtocol::decodeDriveMode(frame.data[1]) == DriveMode::Neutral;
            if (rawStop || rawNeutral)
            {
                commandTransport.reset(can);
            }
            DCMCommandDispatcher::dispatch(frame, *this);
        }
    }
}
