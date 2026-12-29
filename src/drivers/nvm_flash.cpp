#include "drivers/nvm_flash.h"

#include <cstring>

#include "hardware/flash.h"
#include "hardware/regs/addressmap.h"
#include "pico/flash.h"

namespace
{
    constexpr uint32_t StoreOffset = DCM120_NVM_FLASH_OFFSET;
    static_assert(PICO_FLASH_SIZE_BYTES == StoreOffset + NvmFlash::SectorCount * NvmFlash::SectorSize);
    static_assert(FLASH_SECTOR_SIZE == NvmFlash::SectorSize);
    static_assert(FLASH_PAGE_SIZE == NvmFlash::PageSize);

    uint32_t addressOffset(size_t sector, size_t page)
    {
        return StoreOffset + static_cast<uint32_t>(
            sector * NvmFlash::SectorSize + page * NvmFlash::PageSize);
    }

    struct FlashOperation
    {
        uint32_t offset;
        const uint8_t *page;
    };

    void performFlashOperation(void *argument)
    {
        const auto &operation = *static_cast<const FlashOperation *>(argument);
        if (operation.page == nullptr)
        {
            flash_range_erase(operation.offset, NvmFlash::SectorSize);
        }
        else
        {
            flash_range_program(operation.offset, operation.page, NvmFlash::PageSize);
        }
    }
}

void NvmFlash::readPage(size_t sector, size_t page, Page &data)
{
    const auto *source = reinterpret_cast<const uint8_t *>(XIP_BASE + addressOffset(sector, page));
    std::memcpy(data.data(), source, data.size());
}

bool NvmFlash::eraseSector(size_t sector)
{
    FlashOperation operation{addressOffset(sector, 0u), nullptr};
    return flash_safe_execute(performFlashOperation, &operation, 10u) == PICO_OK;
}

bool NvmFlash::programPage(size_t sector, size_t page, const Page &data)
{
    FlashOperation operation{addressOffset(sector, page), data.data()};
    return flash_safe_execute(performFlashOperation, &operation, 10u) == PICO_OK;
}
