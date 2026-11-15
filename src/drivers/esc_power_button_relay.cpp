#include "drivers/esc_power_button_relay.h"

#include "hardware/gpio.h"

void EscPowerButtonRelay::init(
    unsigned int pin, bool enabled, bool activeHigh,
    uint32_t startPressUs, uint32_t stopPressUs,
    uint32_t neutralSettleUs)
{
    // Reinitialization releases a configured output before discarding state.
    if (outputEnabled)
    {
        gpio_put(signalPin, !activeLevel);
    }

    signalPin = pin;
    activeLevel = activeHigh;
    startDurationUs = startPressUs;
    stopDurationUs = stopPressUs;
    settleDurationUs = neutralSettleUs;
    actionRemembered = false;
    phase = Phase::Idle;
    outputEnabled = enabled && startPressUs > 0u &&
        stopPressUs > startPressUs && stopPressUs < 0x80000000u &&
        neutralSettleUs > 0u && neutralSettleUs < 0x80000000u;

    gpio_init(signalPin);
    gpio_disable_pulls(signalPin);
    if (outputEnabled)
    {
        // Preload inactive SIO data before enabling the output driver.
        gpio_put(signalPin, !activeLevel);
        gpio_set_dir(signalPin, GPIO_OUT);
    }
    // Otherwise retain a high-impedance input. External fail-inactive bias and
    // the board interface must be verified before connecting/enabling it.
}

bool EscPowerButtonRelay::request(EscPowerButtonAction action, uint32_t nowUs)
{
    if (!canRequest(action))
    {
        return false;
    }

    lastAction = action;
    actionRemembered = true;
    pressDurationUs = action == EscPowerButtonAction::Start ?
        startDurationUs : stopDurationUs;
    phaseStartedUs = nowUs;
    phase = Phase::NeutralSettling;
    return true;
}

bool EscPowerButtonRelay::canRequest(EscPowerButtonAction action) const
{
    return (action == EscPowerButtonAction::Start ||
            action == EscPowerButtonAction::Stop) && outputEnabled && !busy() &&
        (!actionRemembered || action != lastAction);
}

void EscPowerButtonRelay::update(uint32_t nowUs)
{
    if (phase == Phase::NeutralSettling &&
        nowUs - phaseStartedUs >= settleDurationUs)
    {
        gpio_put(signalPin, activeLevel);
        phaseStartedUs = nowUs;
        phase = Phase::Pressing;
    }
    else if (phase == Phase::Pressing &&
             nowUs - phaseStartedUs >= pressDurationUs)
    {
        gpio_put(signalPin, !activeLevel);
        phase = Phase::Idle;
    }
}

bool EscPowerButtonRelay::busy() const
{
    return phase != Phase::Idle;
}
