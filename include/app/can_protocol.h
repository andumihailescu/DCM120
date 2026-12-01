#pragma once

#include <stddef.h>
#include <stdint.h>

#include "app/drive_mode.h"

namespace DCMProtocol
{
    inline constexpr uint16_t ResponseCanId = 0x120;
    inline constexpr uint16_t CommandCanId = 0x121;
    inline constexpr uint16_t ControlAxesCanId = 0x130u;
    inline constexpr uint8_t ControlAxesDlc = 2u;
    inline constexpr size_t ThrottleByte = 1u;
    // Project-selected physical diagnostics IDs for the isolated DCM120 bench.
    inline constexpr uint16_t UdsRequestCanId = 0x7E0;
    inline constexpr uint16_t UdsResponseCanId = 0x7E8;
    inline constexpr uint8_t BenchMultiframeMarker = 0x7E;

    enum class CommandId : uint8_t
    {
        NotImplemented = 0x00,
        SoftwareVersion = 0x01,
        Reserved = 0x02,
        SetVehicleState = 0x03,
        SetPwmTelemetry = 0x04,
        StartEsc = 0x05,
        StopEsc = 0x06,
    };

    enum class VehicleStateField : size_t
    {
        DriveMode = 0,
    };

    inline constexpr uint8_t VehicleStatePayloadLength = 1;
    inline constexpr uint8_t SoftwareVersionRequestPayloadLength = 0;
    inline constexpr uint8_t SoftwareVersionResponseDlc = 5;
    inline constexpr uint8_t PwmTelemetryRequestDlc = 2;
    inline constexpr uint8_t PwmTelemetryResponseDlc = 3;
    inline constexpr uint8_t EscPowerButtonRequestDlc = 1;

    enum class WireDriveMode : uint8_t
    {
        Forward = 0x00,
        Neutral = 0x01,
        Reverse = 0x02,
    };

    constexpr DriveMode decodeDriveMode(uint8_t value)
    {
        switch (static_cast<WireDriveMode>(value))
        {
        case WireDriveMode::Forward:
            return DriveMode::Forward;
        case WireDriveMode::Reverse:
            return DriveMode::Reverse;
        case WireDriveMode::Neutral:
        default:
            return DriveMode::Neutral;
        }
    }

    static_assert(CommandCanId == 0x121);
    static_assert(static_cast<uint8_t>(CommandId::SetVehicleState) == 0x03);
    static_assert(decodeDriveMode(0x00) == DriveMode::Forward);
    static_assert(decodeDriveMode(0x01) == DriveMode::Neutral);
    static_assert(decodeDriveMode(0x02) == DriveMode::Reverse);
    static_assert(decodeDriveMode(0xFF) == DriveMode::Neutral);
}
