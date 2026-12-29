#include "nvm_flash_model.h"
#include "drivers/nvm_flash.h"

namespace
{
    std::array<std::array<NvmFlash::Page, 2u>, 2u> sectors{};
}

void NvmFlashModel::reset()
{
    for (auto &sector : sectors)
    {
        for (auto &page : sector)
        {
            page.fill(0xFFu);
        }
    }
    failErase = false;
    programCalls = 0u;
    eraseCalls = 0u;
    failProgramCall = 0u;
}

void NvmFlash::readPage(size_t sector, size_t page, Page &data)
{
    data = sectors.at(sector).at(page);
}

bool NvmFlash::eraseSector(size_t sector)
{
    ++NvmFlashModel::eraseCalls;
    auto &pages = sectors.at(sector);
    pages[0].fill(0xFFu);
    if (NvmFlashModel::failErase)
    {
        return false;
    }
    pages[1].fill(0xFFu);
    return true;
}

bool NvmFlash::programPage(size_t sector, size_t page, const Page &data)
{
    ++NvmFlashModel::programCalls;
    auto &target = sectors.at(sector).at(page);
    const bool fails = NvmFlashModel::programCalls == NvmFlashModel::failProgramCall;
    if (fails)
    {
        // Model a partial page write before interruption.
        target[0] &= static_cast<uint8_t>(data[0] | 0x02u);
        return false;
    }
    for (size_t index = 0u; index < target.size(); ++index)
    {
        target[index] &= data[index];
    }
    return true;
}
