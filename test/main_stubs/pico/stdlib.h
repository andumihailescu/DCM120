#pragma once
#include "app/app.h"
inline void stdio_init_all() { FakeMain::calls.emplace_back("stdio"); }
inline void tight_loop_contents()
{
    FakeMain::calls.emplace_back("failed_init_loop");
    throw FakeMain::Stop{};
}
inline void sleep_us(unsigned int)
{
    FakeMain::calls.emplace_back("sleep");
    if (FakeMain::calls.size() > 8) throw FakeMain::Stop{};
}
