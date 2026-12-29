#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace NvmFlash
{
    inline constexpr size_t SectorCount = 2u;
    inline constexpr size_t SectorSize = 4096u;
    inline constexpr size_t PageSize = 256u;
    using Page = std::array<uint8_t, PageSize>;

    void readPage(size_t sector, size_t page, Page &data);
    bool eraseSector(size_t sector);
    bool programPage(size_t sector, size_t page, const Page &data);
}
