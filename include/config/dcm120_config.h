#pragma once

#include <stdint.h>

#include "config/build_calendar.h"

// Single application-version tuple used by firmware and CMake metadata.
#define DCM120_SOFTWARE_VERSION_MAJOR 0
#define DCM120_SOFTWARE_VERSION_MINOR 1
#define DCM120_SOFTWARE_VERSION_PATCH 0

#ifndef DCM120_SPEED_INPUT_PIN
#define DCM120_SPEED_INPUT_PIN 15
#endif

#ifndef DCM120_ESC_OUTPUT_PIN
#define DCM120_ESC_OUTPUT_PIN 14
#endif

#ifndef DCM120_ESC_DIRECTION_PIN
#define DCM120_ESC_DIRECTION_PIN 13
#endif

#ifndef DCM120_CAN_RX_PIN
#define DCM120_CAN_RX_PIN 16
#endif

#ifndef DCM120_CAN_CS_PIN
#define DCM120_CAN_CS_PIN 17
#endif

#ifndef DCM120_CAN_SCK_PIN
#define DCM120_CAN_SCK_PIN 18
#endif

#ifndef DCM120_CAN_TX_PIN
#define DCM120_CAN_TX_PIN 19
#endif

#ifndef DCM120_CAN_INT_PIN
#define DCM120_CAN_INT_PIN 20
#endif

#ifndef DCM120_ESC_RELAY_PIN
#define DCM120_ESC_RELAY_PIN 21
#endif
#ifndef DCM120_ESC_RELAY_ENABLED
#define DCM120_ESC_RELAY_ENABLED 1
#endif
#ifndef DCM120_ESC_RELAY_ACTIVE_LEVEL
#define DCM120_ESC_RELAY_ACTIVE_LEVEL 1
#endif
#ifndef DCM120_ESC_START_PRESS_US
#define DCM120_ESC_START_PRESS_US 100000
#endif
#ifndef DCM120_ESC_STOP_PRESS_US
#define DCM120_ESC_STOP_PRESS_US 2000000
#endif

namespace DCM120Config
{
    namespace SoftwareVersion
    {
        static_assert(DCM120_SOFTWARE_VERSION_MAJOR >= 0 && DCM120_SOFTWARE_VERSION_MAJOR <= 255);
        static_assert(DCM120_SOFTWARE_VERSION_MINOR >= 0 && DCM120_SOFTWARE_VERSION_MINOR <= 255);
        static_assert(DCM120_SOFTWARE_VERSION_PATCH >= 0 && DCM120_SOFTWARE_VERSION_PATCH <= 255);

        inline constexpr uint8_t Major = DCM120_SOFTWARE_VERSION_MAJOR;
        inline constexpr uint8_t Minor = DCM120_SOFTWARE_VERSION_MINOR;
        inline constexpr uint8_t Patch = DCM120_SOFTWARE_VERSION_PATCH;
        inline constexpr uint8_t IsoWeek = BuildCalendar::Week;
        inline constexpr uint16_t IsoYear = BuildCalendar::Year;
        inline constexpr uint8_t IsoYearShort = BuildCalendar::YearShort;
    }

    namespace Pins
    {
        inline constexpr unsigned int SpeedInput = DCM120_SPEED_INPUT_PIN;
        inline constexpr unsigned int EscOutput = DCM120_ESC_OUTPUT_PIN;
        inline constexpr unsigned int EscDirection =
            DCM120_ESC_DIRECTION_PIN;
        inline constexpr unsigned int CanRx = DCM120_CAN_RX_PIN;
        inline constexpr unsigned int CanCs = DCM120_CAN_CS_PIN;
        inline constexpr unsigned int CanSck = DCM120_CAN_SCK_PIN;
        inline constexpr unsigned int CanTx = DCM120_CAN_TX_PIN;
        inline constexpr unsigned int CanInterrupt = DCM120_CAN_INT_PIN;
        inline constexpr unsigned int EscRelay = DCM120_ESC_RELAY_PIN;
    }

    namespace RcPwm
    {
        inline constexpr uint16_t MinimumPulseUs = 900;
        inline constexpr uint16_t NeutralPulseUs = 1500;
        inline constexpr uint16_t MaximumPulseUs = 2100;
        inline constexpr uint32_t FramePeriodUs = 20000;
        inline constexpr uint32_t SignalTimeoutUs = 100000;

        static_assert(MinimumPulseUs < NeutralPulseUs);
        static_assert(NeutralPulseUs < MaximumPulseUs);
        static_assert(MaximumPulseUs < FramePeriodUs);
    }

    namespace Can
    {
        inline constexpr uint32_t SpiClockHz = 10000000;
        inline constexpr uint32_t RetryIntervalUs = 1000000;
        inline constexpr uint8_t FramesPerUpdate = 8;
        inline constexpr uint32_t PwmTelemetryIntervalUs = 10000;
    }

    namespace Safety
    {
        inline constexpr uint32_t WatchdogTimeoutMs = 250;
    }

    namespace EscRelay
    {
        inline constexpr bool Enabled = DCM120_ESC_RELAY_ENABLED != 0;
        inline constexpr bool ActiveHigh = DCM120_ESC_RELAY_ACTIVE_LEVEL == 1;
        inline constexpr uint32_t StartPressUs = DCM120_ESC_START_PRESS_US;
        inline constexpr uint32_t StopPressUs = DCM120_ESC_STOP_PRESS_US;
        static_assert(DCM120_ESC_RELAY_ENABLED == 0 || DCM120_ESC_RELAY_ENABLED == 1);
        static_assert(!Enabled || DCM120_ESC_RELAY_ACTIVE_LEVEL == 0 || DCM120_ESC_RELAY_ACTIVE_LEVEL == 1,
            "Verify the actual relay/interface polarity before enabling");
        static_assert(!Enabled || (StartPressUs > 0u && StopPressUs > StartPressUs && StopPressUs < 0x80000000u),
            "Configure verified bounded short/start and longer/stop press durations");
    }

    static_assert(Pins::EscRelay == 20u || Pins::EscRelay == 21u ||
                  Pins::EscRelay == 22u || (Pins::EscRelay >= 26u && Pins::EscRelay <= 28u),
                  "Relay signal must use an exposed Pico 2 GPIO >=20");
    static_assert(Pins::EscRelay != Pins::SpeedInput && Pins::EscRelay != Pins::EscOutput &&
                  Pins::EscRelay != Pins::EscDirection && Pins::EscRelay != Pins::CanRx &&
                  Pins::EscRelay != Pins::CanCs && Pins::EscRelay != Pins::CanSck &&
                  Pins::EscRelay != Pins::CanTx, "Relay GPIO conflicts with another configured signal");

    static_assert(Pins::SpeedInput != Pins::EscOutput);
    static_assert(Pins::SpeedInput != Pins::EscDirection);
    static_assert(Pins::SpeedInput != Pins::CanRx);
    static_assert(Pins::SpeedInput != Pins::CanCs);
    static_assert(Pins::SpeedInput != Pins::CanSck);
    static_assert(Pins::SpeedInput != Pins::CanTx);
    static_assert(Pins::EscOutput != Pins::EscDirection);
    static_assert(Pins::EscOutput != Pins::CanRx);
    static_assert(Pins::EscOutput != Pins::CanCs);
    static_assert(Pins::EscOutput != Pins::CanSck);
    static_assert(Pins::EscOutput != Pins::CanTx);
    static_assert(Pins::EscDirection != Pins::CanRx);
    static_assert(Pins::EscDirection != Pins::CanCs);
    static_assert(Pins::EscDirection != Pins::CanSck);
    static_assert(Pins::EscDirection != Pins::CanTx);
    static_assert(Pins::CanRx != Pins::CanCs);
    static_assert(Pins::CanRx != Pins::CanSck);
    static_assert(Pins::CanRx != Pins::CanTx);
    static_assert(Pins::CanCs != Pins::CanSck);
    static_assert(Pins::CanCs != Pins::CanTx);
    static_assert(Pins::CanSck != Pins::CanTx);

    static_assert(Pins::SpeedInput < 30u);
    static_assert(Pins::EscOutput < 30u);
    static_assert(Pins::EscDirection < 30u);
    static_assert(Pins::CanRx < 30u);
    static_assert(Pins::CanCs < 30u);
    static_assert(Pins::CanSck < 30u);
    static_assert(Pins::CanTx < 30u);
    static_assert(Pins::CanInterrupt < 30u && Pins::CanInterrupt != Pins::SpeedInput &&
        Pins::CanInterrupt != Pins::EscOutput && Pins::CanInterrupt != Pins::EscDirection &&
        Pins::CanInterrupt != Pins::CanRx && Pins::CanInterrupt != Pins::CanCs &&
        Pins::CanInterrupt != Pins::CanSck && Pins::CanInterrupt != Pins::CanTx &&
        Pins::CanInterrupt != Pins::EscRelay, "CAN INT GPIO conflicts with another signal or is invalid");

    // EscOutput instances configure an entire PWM slice during init. Keep the
    // independent throttle and direction outputs on separate slices so one
    // cannot reset the other's compare register. This mapping is valid for
    // the GPIO range accepted above on RP2350.
    static_assert(((Pins::EscOutput >> 1u) & 7u) != ((Pins::EscDirection >> 1u) & 7u), "ESC throttle and direction GPIOs must use different PWM slices");

    // SPI0 alternate-function mappings available on RP2350 GPIOs.
    static_assert(Pins::CanRx == 0u || Pins::CanRx == 4u || Pins::CanRx == 16u || Pins::CanRx == 20u, "DCM120_CAN_RX_PIN must be a valid SPI0 RX GPIO");
    static_assert(Pins::CanSck == 2u || Pins::CanSck == 6u || Pins::CanSck == 18u || Pins::CanSck == 22u, "DCM120_CAN_SCK_PIN must be a valid SPI0 SCK GPIO");
    static_assert(Pins::CanTx == 3u || Pins::CanTx == 7u || Pins::CanTx == 19u || Pins::CanTx == 23u, "DCM120_CAN_TX_PIN must be a valid SPI0 TX GPIO");
}
