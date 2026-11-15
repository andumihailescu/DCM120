#pragma once

#include <stdint.h>

// Button actions are attempts; this driver has no ESC power-state feedback.
enum class EscPowerButtonAction : uint8_t
{
    Start,
    Stop,
};

class EscPowerButtonRelay
{
public:
    void init(unsigned int pin, bool enabled, bool activeHigh,
              uint32_t startPressUs, uint32_t stopPressUs,
              uint32_t neutralSettleUs);
    bool request(EscPowerButtonAction action, uint32_t nowUs);
    bool canRequest(EscPowerButtonAction action) const;
    void update(uint32_t nowUs);
    bool busy() const;

private:
    enum class Phase : uint8_t
    {
        Idle,
        NeutralSettling,
        Pressing,
    };

    unsigned int signalPin = 0;
    bool outputEnabled = false;
    bool activeLevel = false;
    bool actionRemembered = false;
    EscPowerButtonAction lastAction = EscPowerButtonAction::Start;
    uint32_t startDurationUs = 0;
    uint32_t stopDurationUs = 0;
    uint32_t settleDurationUs = 0;
    uint32_t phaseStartedUs = 0;
    uint32_t pressDurationUs = 0;
    Phase phase = Phase::Idle;
};
