#include <iostream>
#include "app/app.h"

// Compile the production entry point against deterministic API fakes.
#define main dcm120FirmwareMain
#include "../DCM120.cpp"
#undef main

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
    void run(bool initSucceeds, bool updateStalls, bool hardResetReady = false)
    {
        FakeMain::calls.clear();
        FakeMain::initSucceeds = initSucceeds;
        FakeMain::updateStalls = updateStalls;
        FakeMain::hardResetReady = hardResetReady;
        FakeMain::watchdogTimeoutMs = 0;
        try { dcm120FirmwareMain(); } catch (const FakeMain::Stop &) {}
    }
}
int main()
{
    run(true, false);
    const std::vector<std::string> expected = {
        "stdio", "init", "enable", "update", "feed", "sleep",
        "update", "feed", "sleep"};
    check(FakeMain::calls == expected,
        "watchdog is enabled once after init and fed after each completed update");
    check(FakeMain::watchdogTimeoutMs == 250 && FakeMain::pauseOnDebug,
        "entry point uses configured 250 ms watchdog with debug pause");
    run(true, true);
    const std::vector<std::string> stalled = {"stdio", "init", "enable", "update"};
    check(FakeMain::calls == stalled,
        "stalled app update cannot reach watchdog feed");
    run(false, false);
    const std::vector<std::string> failed = {"stdio", "init", "failed_init_loop"};
    check(FakeMain::calls == failed,
        "failed init never enters app update or watchdog feeding loop");
    run(true, false, true);
    const std::vector<std::string> reset = {"stdio", "init", "enable", "update", "normal_reboot", "failed_init_loop"};
    check(FakeMain::calls == reset,
        "confirmed hard reset triggers normal boot without another watchdog feed or App update");
    if (failures == 0)
        std::cout << "All DCM120 native entry/watchdog tests passed.\n";
    return failures == 0 ? 0 : 1;
}
