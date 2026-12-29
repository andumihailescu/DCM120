#pragma once

#include <cstddef>

namespace NvmFlashModel
{
    inline bool failErase = false;
    inline size_t programCalls = 0u;
    inline size_t eraseCalls = 0u;
    inline size_t failProgramCall = 0u;
    void reset();
}
