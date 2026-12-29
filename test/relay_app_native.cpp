#include <cstdint>
#include <iostream>

#include "app/app.h"
#include "app/can_commands.h"
#include "config/dcm120_config.h"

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
    bool requestEsc(App &app, std::uint8_t action)
    {
        const std::uint8_t command[] = {2u, action};
        return DCMCommandDispatcher::dispatchMessage(command, sizeof(command), app) ==
            DCMCommandDispatcher::CommandStatus::Accepted;
    }

    void queueDrive(std::uint8_t mode)
    {
        can_frame frame{};
        frame.can_id = 0x121u;
        frame.can_dlc = 7u;
        frame.data[0] = 0x7Eu;
        frame.data[1] = 0x20u;
        frame.data[2] = 28u;
        frame.data[4] = 2u;
        frame.data[5] = 3u;
        frame.data[6] = mode;
        FakeCan::incoming.push_back(frame);
        FakeCan::receiveErrors.push_back(MCP2515::ERROR_OK);
    }
    void sendFullThrottle(App &app)
    {
        for (std::uint8_t demand : {std::uint8_t{0u}, std::uint8_t{255u}})
        {
            can_frame frame{};
            frame.can_id = 0x130u;
            frame.can_dlc = 5u;
            frame.data[1] = demand;
            frame.data[3] = 1u;
            FakeCan::incoming.push_back(frame);
            FakeCan::receiveErrors.push_back(MCP2515::ERROR_OK);
        }
        FakeHardware::nowUs += 3000u;
        app.update();
        app.update();
        FakeHardware::nowUs += 10000u;
        app.update();
    }
}

int main()
{
    App app;
    check(!requestEsc(app, 1u), "uninitialized START rejected");
    check(app.init(), "App initializes");
    if (!DCM120Config::EscRelay::Enabled)
    {
        app.setDriveMode(DriveMode::Forward);
        check(!requestEsc(app, 1u) &&
              app.driveMode() == DriveMode::Forward,
              "disabled START has no drive side effect");
        check(!requestEsc(app, 0u) &&
              app.driveMode() == DriveMode::Neutral &&
              !FakeHardware::gpioDirections[DCM120Config::Pins::EscRelay] && FakeHardware::gpioWrites[DCM120Config::Pins::EscRelay] == 0u,
              "disabled STOP selects neutral without driving relay");
        std::cout << "Disabled relay App failures: " << failures << '\n';
        return failures == 0 ? 0 : 1;
    }
    constexpr uint32_t settleUs = DCM120Config::RcPwm::FramePeriodUs +
        DCM120Config::RcPwm::NeutralPulseUs;
    constexpr uint32_t startUs = DCM120Config::EscRelay::StartPressUs;
    constexpr uint32_t stopUs = DCM120Config::EscRelay::StopPressUs;
    check(FakeHardware::gpioDirections[DCM120Config::Pins::EscRelay] && !FakeHardware::gpioLevels[DCM120Config::Pins::EscRelay],
          "configured GP21 initialized inactive");
    app.setDriveMode(DriveMode::Forward);
    check(!requestEsc(app, 1u), "START while nonneutral rejected");
    app.setDriveMode(DriveMode::Neutral);
    FakeHardware::nowUs = 100000u;
    check(requestEsc(app, 1u), "logical START accepted");
    app.setDriveMode(DriveMode::Forward);
    check(app.driveMode() == DriveMode::Neutral, "drive request inhibited during neutral wait");
    FakeHardware::nowUs += settleUs - 1u;
    app.update();
    check(!FakeHardware::gpioLevels[DCM120Config::Pins::EscRelay], "relay waits whole frame plus complete neutral pulse");
    ++FakeHardware::nowUs;
    app.update();
    check(FakeHardware::gpioLevels[DCM120Config::Pins::EscRelay], "relay asserts at neutral settle boundary");
    check(!requestEsc(app, 1u) &&
          !requestEsc(app, 0u), "busy duplicates/opposite rejected");
    FakeHardware::nowUs += startUs;
    queueDrive(0u);
    app.update();
    check(!FakeHardware::gpioLevels[DCM120Config::Pins::EscRelay] && app.driveMode() == DriveMode::Neutral,
          "release boundary receive batch cannot enable drive");
    check(!requestEsc(app, 1u), "completed START duplicate rejected");
    app.setDriveMode(DriveMode::Forward);
    sendFullThrottle(app);
    app.update();
    check(FakeHardware::levels[7][0] == 1512u, "fresh CAN demand produces actual nonneutral throttle");
    check(requestEsc(app, 0u) && app.driveMode() == DriveMode::Neutral,
          "literal STOP accepted from driving and immediately selects neutral");
    check(FakeHardware::levels[7][0] == 1500u, "STOP removes actual nonneutral throttle before relay");
    FakeHardware::nowUs += settleUs;
    app.update();
    check(FakeHardware::gpioLevels[DCM120Config::Pins::EscRelay], "STOP asserts after neutral wait");
    FakeHardware::nowUs += stopUs - 1u;
    app.update();
    check(FakeHardware::gpioLevels[DCM120Config::Pins::EscRelay], "STOP retains independently configured longer duration");
    ++FakeHardware::nowUs;
    app.update();
    check(!FakeHardware::gpioLevels[DCM120Config::Pins::EscRelay] && app.driveMode() == DriveMode::Neutral,
          "STOP releases without restoring previous drive mode");
    check(!requestEsc(app, 0u), "completed STOP duplicate rejected");
    app.setDriveMode(DriveMode::Forward);
    sendFullThrottle(app);
    app.update();
    check(FakeHardware::levels[7][0] == 1512u, "later explicit drive command produces throttle");
    check(!requestEsc(app, 0u) &&
          app.driveMode() == DriveMode::Neutral && FakeHardware::levels[7][0] == 1500u,
          "duplicate STOP still neutralizes actual throttle without another press");
    check(requestEsc(app, 1u), "START after STOP accepted");
    check(!requestEsc(app, 2u), "unknown logical ESC action rejected");
    std::cout << "Relay App failures: " << failures << '\n';
    return failures == 0 ? 0 : 1;
}
