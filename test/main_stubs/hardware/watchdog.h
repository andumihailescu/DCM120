#pragma once
#include "app/app.h"
inline void watchdog_enable(unsigned int timeoutMs, bool pauseOnDebug)
{
    FakeMain::calls.emplace_back("enable");
    FakeMain::watchdogTimeoutMs = timeoutMs;
    FakeMain::pauseOnDebug = pauseOnDebug;
}
inline void watchdog_update() { FakeMain::calls.emplace_back("feed"); }
inline void watchdog_reboot(unsigned int pc, unsigned int sp, unsigned int delayMs)
{
    FakeMain::calls.emplace_back((pc == 0u && sp == 0u && delayMs == 0u) ?
        "normal_reboot" : "unexpected_reboot_parameters");
}
