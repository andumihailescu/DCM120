#pragma once
#include <string>
#include <vector>
namespace FakeMain
{
    struct Stop {};
    inline std::vector<std::string> calls;
    inline bool initSucceeds = true;
    inline bool updateStalls = false;
    inline bool hardResetReady = false;
    inline unsigned int watchdogTimeoutMs = 0;
    inline bool pauseOnDebug = false;
}
class App
{
public:
    bool init()
    {
        FakeMain::calls.emplace_back("init");
        return FakeMain::initSucceeds;
    }
    void update()
    {
        FakeMain::calls.emplace_back("update");
        if (FakeMain::updateStalls) throw FakeMain::Stop{};
    }
    bool hardResetReady() const { return FakeMain::hardResetReady; }
};
