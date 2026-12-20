#include <cstdint>
#include <iostream>

#include "drivers/esc_power_button_relay.h"
#include "hardware/gpio.h"

namespace
{
    unsigned int checks = 0u;
    unsigned int failures = 0u;
    constexpr unsigned int RelayPin = 20u;
    // Synthetic fixture values; these are not ESC operating specifications.
    constexpr std::uint32_t SettleUs = 20000u;
    constexpr std::uint32_t StartUs = 137u;
    constexpr std::uint32_t StopUs = 911u;

    void check(bool condition, const char *description)
    {
        ++checks;
        if (!condition)
        {
            ++failures;
            std::cerr << "FAIL: " << description << '\n';
        }
    }

    void exerciseCycle(bool activeHigh, std::uint32_t beginUs)
    {
        EscPowerButtonRelay relay;
        relay.init(RelayPin, true, activeHigh, StartUs, StopUs, SettleUs);
        check(!relay.busy() && FakeHardware::gpioDirections[RelayPin] == GPIO_OUT &&
                  FakeHardware::gpioLevels[RelayPin] != activeHigh,
              "init leaves configured relay output inactive");
        const unsigned int beforeRequest = FakeHardware::gpioWrites[RelayPin];
        check(!relay.request(static_cast<EscPowerButtonAction>(0xFFu), beginUs) &&
                  !relay.busy() && FakeHardware::gpioWrites[RelayPin] == beforeRequest,
              "invalid direct action does not select STOP or remember an operation");
        check(relay.request(EscPowerButtonAction::Start, beginUs),
              "first START is accepted");
        check(relay.busy() && FakeHardware::gpioWrites[RelayPin] == beforeRequest,
              "request does not press before neutral settling");
        check(!relay.request(EscPowerButtonAction::Stop, beginUs + 1u) &&
                  !relay.request(EscPowerButtonAction::Start, beginUs + 2u),
              "busy opposite and repeated requests are rejected");
        relay.update(beginUs + SettleUs - 1u);
        check(FakeHardware::gpioLevels[RelayPin] != activeHigh,
              "relay remains inactive immediately before settling boundary");
        relay.update(beginUs + SettleUs);
        check(relay.busy() && FakeHardware::gpioLevels[RelayPin] == activeHigh,
              "relay presses at exact settling boundary");
        const unsigned int pressedWrites = FakeHardware::gpioWrites[RelayPin];
        check(!relay.request(EscPowerButtonAction::Stop, beginUs + SettleUs + 1u),
              "opposite request cannot merge into an ongoing press");
        relay.update(beginUs + SettleUs + StartUs - 1u);
        check(FakeHardware::gpioLevels[RelayPin] == activeHigh &&
                  FakeHardware::gpioWrites[RelayPin] == pressedWrites,
              "START pulse lasts until its exact release boundary");
        relay.update(beginUs + SettleUs + StartUs);
        check(!relay.busy() && FakeHardware::gpioLevels[RelayPin] != activeHigh,
              "START releases at exact boundary");
        const unsigned int releaseWrites = FakeHardware::gpioWrites[RelayPin];
        relay.update(beginUs + SettleUs + StartUs + 100000u);
        check(!relay.busy() && FakeHardware::gpioWrites[RelayPin] == releaseWrites,
              "rejected STOP was not queued and late service does not replay");
        check(!relay.request(EscPowerButtonAction::Start, beginUs + 200000u),
              "completed START cannot be retriggered by the same command");

        const std::uint32_t stopBeginUs = beginUs + 300000u;
        check(relay.request(EscPowerButtonAction::Stop, stopBeginUs),
              "opposite STOP can follow completed START");
        relay.update(stopBeginUs + SettleUs);
        check(FakeHardware::gpioLevels[RelayPin] == activeHigh,
              "STOP presses after its own neutral-settling period");
        relay.update(stopBeginUs + SettleUs + StartUs);
        check(relay.busy() && FakeHardware::gpioLevels[RelayPin] == activeHigh,
              "STOP uses longer duration rather than START duration");
        relay.update(stopBeginUs + SettleUs + StopUs - 1u);
        check(relay.busy() && FakeHardware::gpioLevels[RelayPin] == activeHigh,
              "STOP remains pressed immediately before release");
        relay.update(stopBeginUs + SettleUs + StopUs + 29u);
        check(!relay.busy() && FakeHardware::gpioLevels[RelayPin] != activeHigh,
              "late service releases STOP once without catch-up pulses");
        check(!relay.request(EscPowerButtonAction::Stop, stopBeginUs + 100000u),
              "completed STOP suppresses repeated STOP");
        check(relay.request(EscPowerButtonAction::Start, stopBeginUs + 100000u),
              "opposite START is accepted without asserting actual ESC state");
        relay.update(stopBeginUs + 100000u + SettleUs);
        check(FakeHardware::gpioLevels[RelayPin] == activeHigh,
              "new START presses after a separate full settling phase");
        relay.init(RelayPin, true, activeHigh, StartUs, StopUs, SettleUs);
        check(!relay.busy() && FakeHardware::gpioLevels[RelayPin] != activeHigh,
              "reinitialization during press releases and clears busy state");
        check(relay.request(EscPowerButtonAction::Start, 0u),
              "reinitialization clears remembered command");
        relay.init(RelayPin, false, activeHigh, StartUs, StopUs, SettleUs);
        check(!relay.busy() && FakeHardware::gpioDirections[RelayPin] == GPIO_IN &&
                  FakeHardware::gpioLevels[RelayPin] != activeHigh &&
                  !relay.request(EscPowerButtonAction::Stop, 0u),
              "disable during operation releases output and rejects commands");
    }

    void exerciseRejectedConfiguration()
    {
        struct Timing
        {
            std::uint32_t startUs;
            std::uint32_t stopUs;
            std::uint32_t settleUs;
        };
        const Timing invalid[] = {
            {0u, StopUs, SettleUs},
            {StartUs, StartUs, SettleUs},
            {StopUs, StartUs, SettleUs},
            {StartUs, 0x80000000u, SettleUs},
            {StartUs, StopUs, 0u},
            {StartUs, StopUs, 0x80000000u},
        };
        for (const Timing &timing : invalid)
        {
            EscPowerButtonRelay relay;
            relay.init(RelayPin, true, true,
                       timing.startUs, timing.stopUs, timing.settleUs);
            const unsigned int writes = FakeHardware::gpioWrites[RelayPin];
            check(FakeHardware::gpioDirections[RelayPin] == GPIO_IN &&
                      !relay.request(EscPowerButtonAction::Start, 0u) &&
                      !relay.request(EscPowerButtonAction::Stop, 0u),
                  "invalid runtime timing configuration cannot enable output");
            relay.update(0xFFFFFFFFu);
            check(!relay.busy() && FakeHardware::gpioWrites[RelayPin] == writes,
                  "invalid configuration stays idle without a GPIO write");
        }
    }
}

int main()
{
    const std::uint32_t beginTimes[] = {0u, 123456u, 0xFFFFF000u, 0xFFFFB200u};
    for (const bool activeHigh : {false, true})
    {
        for (const std::uint32_t beginUs : beginTimes)
        {
            exerciseCycle(activeHigh, beginUs);
        }
    }
    exerciseRejectedConfiguration();
    std::cout << "Independent relay review: " << checks << " checks, "
              << failures << " failures.\n";
    return failures == 0u ? 0 : 1;
}
