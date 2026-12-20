#include <cstdint>
#include <iostream>
#include <initializer_list>

#include "app/can_commands.h"
#include "app/can_protocol.h"
#include "app/app.h"
#include "app/drive_mode.h"
#include "drivers/esc_direction_signal.h"
#include "drivers/pwm_timing.h"
#include "app/throttle_input_validation.h"
#include "mcp2515/can.h"

namespace
{
    int failures = 0;

    void check(bool condition, const char *description)
    {
        if (!condition)
        {
            ++failures;
            std::cerr << "FAIL: " << description << '\n';
        }
    }

    void testThrottlePolicy()
    {
        constexpr std::uint16_t neutralUs = 1500;
        constexpr std::uint32_t timeoutUs = 100000;

        check(
            ThrottleInputValidation::selectOutputPulse(
                PwmSample{1000, 500, true},
                500,
                timeoutUs,
                neutralUs) == 1000,
            "valid brake pulse passes through");
        check(
            ThrottleInputValidation::selectOutputPulse(
                PwmSample{1500, 500, true},
                500,
                timeoutUs,
                neutralUs) == 1500,
            "valid neutral pulse passes through");
        check(
            ThrottleInputValidation::selectOutputPulse(
                PwmSample{2000, 500, true},
                500 + timeoutUs,
                timeoutUs,
                neutralUs) == 2000,
            "full throttle remains valid at timeout boundary");
        check(
            ThrottleInputValidation::selectOutputPulse(
                PwmSample{2000, 500, true},
                501 + timeoutUs,
                timeoutUs,
                neutralUs) == neutralUs,
            "stale pulse selects neutral");
        check(
            ThrottleInputValidation::selectOutputPulse(
                PwmSample{2000, 500, false},
                500,
                timeoutUs,
                neutralUs) == neutralUs,
            "invalid pulse selects neutral");
        check(
            ThrottleInputValidation::isFresh(
                PwmSample{1500, 0xFFFFFFF0u, true},
                0x00000010u,
                32u),
            "timer wraparound preserves a fresh sample");
        check(
            !ThrottleInputValidation::isFresh(
                PwmSample{1500, 0xFFFFFFF0u, true},
                0x00000011u,
                32u),
            "timer wraparound expires after the boundary");
    }

    void testDriveModePolicy()
    {
        constexpr std::uint16_t neutralUs = 1500;

        check(
            DriveModePolicy::InitialMode == DriveMode::Neutral,
            "drive starts in neutral mode");
        check(
            DriveModePolicy::selectThrottlePulseUs(
                DriveMode::Neutral,
                1000,
                neutralUs) == neutralUs,
            "neutral mode overrides brake input");
        check(
            DriveModePolicy::selectThrottlePulseUs(
                DriveMode::Neutral,
                1500,
                neutralUs) == neutralUs,
            "neutral mode preserves neutral input");
        check(
            DriveModePolicy::selectThrottlePulseUs(
                DriveMode::Neutral,
                2000,
                neutralUs) == neutralUs,
            "neutral mode overrides full throttle input");
        check(
            DriveModePolicy::selectThrottlePulseUs(
                DriveMode::Neutral,
                1734,
                neutralUs) == neutralUs,
            "neutral mode overrides intermediate throttle input");
        check(
            DriveModePolicy::selectThrottlePulseUs(
                DriveMode::Forward,
                1000,
                neutralUs) == 1000,
            "forward mode passes through brake");
        check(
            DriveModePolicy::selectThrottlePulseUs(
                DriveMode::Forward,
                1734,
                neutralUs) == 1734,
            "forward mode passes through intermediate throttle");
        check(
            DriveModePolicy::selectThrottlePulseUs(
                DriveMode::Reverse,
                2000,
                neutralUs) == 2000,
            "reverse mode passes through throttle");
        check(
            DriveModePolicy::selectThrottlePulseUs(
                DriveMode::Reverse,
                1500,
                neutralUs) == 1500,
            "reverse mode passes through neutral");
        check(
            DriveModePolicy::selectThrottlePulseUs(
                DriveMode::Forward,
                2000,
                neutralUs,
                true) == neutralUs,
            "drive transition inhibits forward throttle");
        check(
            DriveModePolicy::selectThrottlePulseUs(
                DriveMode::Reverse,
                2000,
                neutralUs,
                true) == neutralUs,
            "drive transition inhibits reverse throttle");
        check(
            DriveModePolicy::directionFor(DriveMode::Forward) ==
                MotorDirection::Forward,
            "forward mode selects forward AUX direction");
        check(
            DriveModePolicy::directionFor(DriveMode::Neutral) ==
                MotorDirection::Forward,
            "neutral mode selects forward AUX direction");
        check(
            DriveModePolicy::directionFor(DriveMode::Reverse) ==
                MotorDirection::Reverse,
            "reverse mode selects reverse AUX direction");
        check(
            DriveModePolicy::normalize(
                static_cast<DriveMode>(0xFFu)) ==
                DriveMode::Neutral,
            "unknown drive mode fails safe to neutral");
        check(
            !DriveModePolicy::settleElapsed(
                20099,
                100,
                20000),
            "direction settle remains active before one frame");
        check(
            DriveModePolicy::settleElapsed(
                20100,
                100,
                20000),
            "direction settle ends at one frame");
        check(
            DriveModePolicy::settleElapsed(
                0x00000010u,
                0xFFFFFFF0u,
                32u),
            "direction settle handles timer wraparound");
        check(
            DriveModePolicy::nextTransitionPhase(
                DriveTransitionPhase::NeutralBeforeDirection) ==
                DriveTransitionPhase::DirectionSettling,
            "transition changes direction after neutral phase");
        check(
            DriveModePolicy::nextTransitionPhase(
                DriveTransitionPhase::DirectionSettling) ==
                DriveTransitionPhase::None,
            "transition resumes throttle after direction phase");
        check(
            DriveModePolicy::preserveDirectionSettling(
                DriveTransitionPhase::DirectionSettling) ==
                DriveTransitionPhase::DirectionSettling,
            "matching AUX direction preserves its settling guard");
        check(
            DriveModePolicy::preserveDirectionSettling(
                DriveTransitionPhase::NeutralBeforeDirection) ==
                DriveTransitionPhase::None,
            "matching AUX direction cancels an obsolete pending change");
    }

    void testEscDirectionSignal()
    {
        check(
            EscDirectionSignal::pulseUs(MotorDirection::Reverse) ==
                1000,
            "reverse direction uses a 1000 us pulse");
        check(
            EscDirectionSignal::pulseUs(MotorDirection::Forward) ==
                2000,
            "forward direction uses a 2000 us pulse");
        check(
            EscDirectionSignal::InitialDirection ==
                MotorDirection::Forward,
            "ESC direction starts in forward");
    }

    void testPwmTiming()
    {
        check(PwmTiming::divider16(125000000u) == 2000u,
              "125 MHz divider");
        check(PwmTiming::divider16(133333333u) == 2133u,
              "fractional clock divider rounding");
        check(PwmTiming::divider16(150000000u) == 2400u,
              "150 MHz divider");
        check(PwmTiming::divider16(200000000u) == 3200u,
              "200 MHz divider");
        check(
            PwmTiming::microsecondsToCounts(
                133333333u,
                2133u,
                20000u) == 20003u,
            "odd system clock period count");
        check(
            PwmTiming::microsecondsToCounts(
                133333333u,
                2133u,
                1500u) == 1500u,
            "odd system clock pulse count");
        check(
            PwmTiming::microsecondsToCounts(
                150000000u,
                2400u,
                1000u) == 1000u,
            "direction reverse pulse count");
        check(
            PwmTiming::microsecondsToCounts(
                150000000u,
                2400u,
                2000u) == 2000u,
            "direction forward pulse count");
        check(
            PwmTiming::microsecondsToCounts(
                150000000u,
                2400u,
                20000u) == 20000u,
            "PWM TOP uses a 20000-count period");
        check(
            PwmTiming::microsecondsToCounts(
                150000000u,
                0u,
                1500u) == 0u,
            "zero divider is rejected safely");
    }

    void testDcmProtocol()
    {
        check(
            DCMProtocol::ResponseCanId == 0x120,
            "DCM response CAN ID");
        check(
            DCMProtocol::CommandCanId == 0x121,
            "DCM command CAN ID");
        check(
            static_cast<std::uint8_t>(
                DCMProtocol::CommandId::SetVehicleState) ==
                0x03,
            "vehicle-state command ID");
        check(
            DCMProtocol::VehicleStatePayloadLength == 1,
            "vehicle-state payload contains drive mode");
        check(
            DCMProtocol::decodeDriveMode(0x00) ==
                DriveMode::Forward,
            "wire 00 decodes to forward");
        check(
            DCMProtocol::decodeDriveMode(0x01) ==
                DriveMode::Neutral,
            "wire 01 decodes to neutral");
        check(
            DCMProtocol::decodeDriveMode(0x02) ==
                DriveMode::Reverse,
            "wire 02 decodes to reverse");
        check(
            DCMProtocol::decodeDriveMode(0x03) ==
                DriveMode::Neutral,
            "wire 03 fails safe to neutral");
        check(
            DCMProtocol::decodeDriveMode(0xFF) ==
                DriveMode::Neutral,
            "unknown wire mode fails safe to neutral");
    }

    can_frame makeVehicleStateFrame(std::uint8_t driveMode)
    {
        can_frame frame{};
        frame.can_id = DCMProtocol::CommandCanId;
        frame.can_dlc = 2;
        frame.data[0] = static_cast<std::uint8_t>(
            DCMProtocol::CommandId::SetVehicleState);
        frame.data[1] = driveMode;
        return frame;
    }

    void testCommandDispatch()
    {
        App app;
        const auto dispatch = [&app](const can_frame &message) {
            return DCMCommandDispatcher::dispatchMessage(message.data, message.can_dlc, app) ==
                DCMCommandDispatcher::CommandStatus::Accepted;
        };

        const struct
        {
            std::uint8_t wireMode;
            DriveMode expectedMode;
            const char *description;
        } validModes[] = {
            {0x00, DriveMode::Forward, "dispatch forward"},
            {0x01, DriveMode::Neutral, "dispatch neutral"},
            {0x02, DriveMode::Reverse, "dispatch reverse"},
            {0x03, DriveMode::Neutral, "dispatch invalid to neutral"},
            {0xFF, DriveMode::Neutral, "dispatch FF to neutral"},
        };

        for (const auto &testCase : validModes)
        {
            const can_frame frame =
                makeVehicleStateFrame(testCase.wireMode);
            check(
                dispatch(frame),
                testCase.description);
            check(
                app.driveMode() == testCase.expectedMode,
                testCase.description);
        }

        const auto checkIgnored =
            [&app, &dispatch](
                const can_frame &frame,
                const char *description) {
                app.setDriveMode(DriveMode::Forward);
                const std::size_t callsBefore =
                    app.setDriveModeCalls();

                check(
                    !dispatch(frame),
                    description);
                check(
                    app.driveMode() == DriveMode::Forward &&
                        app.setDriveModeCalls() == callsBefore,
                    description);
            };

        can_frame empty = makeVehicleStateFrame(0x01);
        empty.can_dlc = 0;
        checkIgnored(empty, "empty command frame ignored");

        can_frame missingPayload = makeVehicleStateFrame(0x01);
        missingPayload.can_dlc = 1;
        checkIgnored(
            missingPayload,
            "missing vehicle-state payload ignored");

        can_frame longPayload = makeVehicleStateFrame(0x01);
        longPayload.can_dlc = 3;
        longPayload.data[2] = 0;
        checkIgnored(
            longPayload,
            "long vehicle-state payload ignored");

        can_frame unknownCommand = makeVehicleStateFrame(0x01);
        unknownCommand.data[0] = 0x7F;
        checkIgnored(unknownCommand, "unknown command ignored");

        can_frame invalidDlc = makeVehicleStateFrame(0x01);
        invalidDlc.can_dlc = CAN_MAX_DLEN + 1;
        checkIgnored(invalidDlc, "oversized DLC ignored");

        // Independent wire contract: 02/DLC2 (00/01) and 03/DLC2.
        // Rejected frames must neither change mode nor invoke the application.
        for (unsigned int commandId = 0; commandId < 256u; ++commandId)
        {
            for (unsigned int dlc = 0; dlc < 256u; ++dlc)
            {
                app.setDriveMode(DriveMode::Forward);
                const size_t callsBefore = app.setDriveModeCalls();
                const size_t buttonCallsBefore = app.escButtonCalls();
                can_frame frame = makeVehicleStateFrame(0x01u);
                frame.data[0] = static_cast<uint8_t>(commandId);
                frame.can_dlc = static_cast<uint8_t>(dlc);
                const bool accepted = dispatch(frame);

                if (commandId == 0x02u && dlc == 2u)
                {
                    check(accepted && app.escButtonCalls() == buttonCallsBefore + 1u &&
                        app.escButtonAction() == EscPowerButtonAction::Start &&
                        app.setDriveModeCalls() == callsBefore,
                        "ESC button command invokes exactly its own action");
                }
                else if (commandId == 0x03u && dlc == 2u)
                {
                    check(accepted && app.driveMode() == DriveMode::Neutral &&
                        app.setDriveModeCalls() == callsBefore + 1u &&
                        app.escButtonCalls() == buttonCallsBefore,
                        "implemented command has exact payload and one application effect");
                }
                else
                {
                    check(!accepted && app.driveMode() == DriveMode::Forward &&
                        app.setDriveModeCalls() == callsBefore &&
                        app.escButtonCalls() == buttonCallsBefore,
                        "unsupported or malformed command has no application effect");
                }
            }
        }

        can_frame escRequest = makeVehicleStateFrame(0u);
        escRequest.data[0] = 2u;
        for (unsigned int action = 0u; action < 256u; ++action)
        {
            escRequest.data[1] = static_cast<uint8_t>(action);
            const size_t callsBefore = app.escButtonCalls();
            const bool accepted = dispatch(escRequest);
            check(accepted == (action <= 1u) &&
                app.escButtonCalls() == callsBefore + (action <= 1u ? 1u : 0u),
                "only 00 and 01 reach the ESC handler");
            if (accepted)
            {
                check(app.escButtonAction() == (action == 0u ? EscPowerButtonAction::Stop :
                    EscPowerButtonAction::Start), "ESC action matches the wire byte");
            }
        }
        for (unsigned int value = 0; value < 256u; ++value)
        {
            const can_frame frame = makeVehicleStateFrame(static_cast<uint8_t>(value));
            DriveMode expected = DriveMode::Neutral;
            if (value == 0u)
            {
                expected = DriveMode::Forward;
            }
            else if (value == 2u)
            {
                expected = DriveMode::Reverse;
            }
            const size_t callsBefore = app.setDriveModeCalls();
            check(dispatch(frame) &&
                app.driveMode() == expected && app.setDriveModeCalls() == callsBefore + 1u,
                "every mode byte decodes and invokes application exactly once");
        }
    }
}

int main()
{
    testThrottlePolicy();
    const int policyFailures = failures;
    std::cout << "DCM-FND-003 policy assertions: " << policyFailures
        << " failure(s).\n";
    testDriveModePolicy();
    testEscDirectionSignal();
    testPwmTiming();
    testDcmProtocol();
    testCommandDispatch();

    if (failures == policyFailures)
    {
        std::cout << "PASS: independent drive-policy, PWM conversion and CAN behavior checks.\n";
    }

    if (failures == 0)
    {
        std::cout << "All DCM120 native logic tests passed.\n";
    }

    return failures == 0 ? 0 : 1;
}
