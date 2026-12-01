#include "app/nvm_store.h"

#include <algorithm>
#include <cstring>

#include "drivers/nvm_flash.h"

namespace
{
    using NvmFlash::Page;

    constexpr std::array<uint8_t, 4u> Magic{0x44u, 0x4Eu, 0x56u, 0x01u};
    constexpr uint8_t CommitMarker = 0xA5u;
    constexpr size_t SequenceOffset = Magic.size();
    constexpr size_t ChecksumOffset = SequenceOffset + sizeof(uint32_t);
    constexpr size_t EntriesOffset = ChecksumOffset + sizeof(uint32_t);
    constexpr size_t EntryHeaderSize = 1u + sizeof(NvmStore::Key);
    constexpr size_t NoEntry = NvmFlash::PageSize;
    static_assert(NvmStore::Store::MaximumValueSize == NoEntry - EntriesOffset - EntryHeaderSize);
    static_assert(NvmFlash::SectorCount == 2u);

    struct Bank
    {
        size_t sector = 0u;
        uint32_t sequence = 0u;
        bool valid = false;
    };

    struct Entries
    {
        size_t match = NoEntry;
        size_t end = EntriesOffset;
        bool valid = true;
    };

    uint32_t readWord(const Page &page, size_t offset)
    {
        uint32_t value = 0u;
        for (uint32_t byte = 0u; byte < 4u; ++byte)
        {
            value |= static_cast<uint32_t>(page[offset + byte]) << (8u * byte);
        }
        return value;
    }

    void writeWord(Page &page, size_t offset, uint32_t value)
    {
        for (uint32_t byte = 0u; byte < 4u; ++byte)
        {
            page[offset + byte] = static_cast<uint8_t>(value >> (8u * byte));
        }
    }

    uint32_t crc32(const Page &page, size_t end, bool zeroChecksum)
    {
        uint32_t crc = UINT32_MAX;
        for (size_t index = 0u; index < end; ++index)
        {
            if (!zeroChecksum || index < ChecksumOffset || index >= EntriesOffset)
            {
                crc ^= page[index];
            }
            for (uint8_t bit = 0u; bit < 8u; ++bit)
            {
                const bool lowBitSet = (crc & 1u) != 0u;
                crc >>= 1u;
                if (lowBitSet)
                {
                    crc ^= 0xEDB88320u;
                }
            }
        }
        return ~crc;
    }

    Entries findEntry(const Page &page, NvmStore::Key key)
    {
        Entries entries{};
        while (entries.end < page.size() && page[entries.end] != 0xFFu)
        {
            const size_t valueSize = page[entries.end];
            if (valueSize == 0u || EntryHeaderSize + valueSize > page.size() - entries.end)
            {
                entries.valid = false;
                return entries;
            }
            const auto entryKey = readWord(page, entries.end + 1u);
            if (entryKey == key)
            {
                entries.match = entries.end;
            }
            entries.end += EntryHeaderSize + valueSize;
        }
        return entries;
    }

    bool decodeLegacy(Page &page, const NvmStore::LegacySingleValue &legacy)
    {
        if (legacy.key == 0u || legacy.size == 0u ||
            legacy.size > NvmStore::Store::MaximumValueSize ||
            !std::equal(legacy.magic.begin(), legacy.magic.end(), page.begin()))
        {
            return false;
        }
        constexpr size_t OldValueOffset = ChecksumOffset;
        const size_t checksum = OldValueOffset + legacy.size;
        if (readWord(page, checksum) != crc32(page, checksum, false))
        {
            return false;
        }
        // Convert only in RAM. A later changed value commits the new format.
        const size_t newValueOffset = EntriesOffset + EntryHeaderSize;
        std::memmove(page.data() + newValueOffset, page.data() + OldValueOffset, legacy.size);
        std::fill(page.data() + newValueOffset + legacy.size, page.data() + page.size(), 0xFFu);
        std::copy(Magic.begin(), Magic.end(), page.begin());
        page[EntriesOffset] = static_cast<uint8_t>(legacy.size);
        writeWord(page, EntriesOffset + 1u, legacy.key);
        writeWord(page, ChecksumOffset, crc32(page, page.size(), true));
        return true;
    }

    Bank readBank(size_t sector, Page &page, const NvmStore::LegacySingleValue &legacy)
    {
        NvmFlash::readPage(sector, 1u, page);
        if (page[0] != CommitMarker)
        {
            return {};
        }
        NvmFlash::readPage(sector, 0u, page);
        bool valid = false;
        if (std::equal(Magic.begin(), Magic.end(), page.begin()))
        {
            valid = readWord(page, ChecksumOffset) == crc32(page, page.size(), true) &&
                findEntry(page, 0u).valid;
        }
        else
        {
            valid = decodeLegacy(page, legacy);
        }
        return {sector, readWord(page, SequenceOffset), valid};
    }

    Bank readNewest(Page &current, Page &scratch, const NvmStore::LegacySingleValue &legacy)
    {
        const Bank first = readBank(0u, current, legacy);
        const Bank second = readBank(1u, scratch, legacy);
        const uint32_t distance = second.sequence - first.sequence;
        if (second.valid && (!first.valid || (distance != 0u && distance < 0x80000000u)))
        {
            current = scratch;
            return second;
        }
        return first;
    }

    bool bankPagesErased(size_t sector, Page &scratch)
    {
        for (size_t page = 0u; page < 2u; ++page)
        {
            NvmFlash::readPage(sector, page, scratch);
            if (!std::all_of(scratch.begin(), scratch.end(), [](uint8_t byte) { return byte == 0xFFu; }))
            {
                return false;
            }
        }
        return true;
    }

    bool validValue(NvmStore::Key key, const uint8_t *data, size_t size)
    {
        return key != 0u && data != nullptr && size > 0u && size <= NvmStore::Store::MaximumValueSize;
    }
}

bool NvmStore::Store::read(Key key, uint8_t *data, size_t size) const
{
    if (!validValue(key, data, size))
    {
        return false;
    }
    Page current{};
    Page scratch{};
    if (!readNewest(current, scratch, legacy).valid)
    {
        return false;
    }
    const size_t offset = findEntry(current, key).match;
    if (offset == NoEntry || current[offset] != size)
    {
        return false;
    }
    std::memcpy(data, current.data() + offset + EntryHeaderSize, size);
    return true;
}

NvmStore::WriteResult NvmStore::Store::write(Key key, const uint8_t *data, size_t size) const
{
    if (!validValue(key, data, size))
    {
        return WriteResult::InvalidArgument;
    }
    Page current{};
    Page scratch{};
    const Bank previous = readNewest(current, scratch, legacy);
    if (!previous.valid)
    {
        current.fill(0xFFu);
    }
    const Entries entries = findEntry(current, key);
    const bool present = entries.match != NoEntry;
    const size_t replaceSize = present ? EntryHeaderSize + current[entries.match] : 0u;
    const size_t offset = present ? entries.match : entries.end;
    const size_t newEntrySize = EntryHeaderSize + size;
    if (present && newEntrySize == replaceSize &&
        std::memcmp(data, current.data() + offset + EntryHeaderSize, size) == 0)
    {
        return WriteResult::Stored;
    }
    const size_t newEnd = entries.end - replaceSize + newEntrySize;
    if (newEnd > current.size())
    {
        return WriteResult::InsufficientSpace;
    }
    const size_t oldTail = offset + replaceSize;
    std::memmove(current.data() + offset + newEntrySize, current.data() + oldTail, entries.end - oldTail);
    std::fill(current.data() + newEnd, current.data() + current.size(), 0xFFu);
    current[offset] = static_cast<uint8_t>(size);
    writeWord(current, offset + 1u, key);
    std::memcpy(current.data() + offset + EntryHeaderSize, data, size);

    const size_t target = previous.valid ? 1u - previous.sector : 0u;
    if (!bankPagesErased(target, scratch) &&
        (!NvmFlash::eraseSector(target) || !bankPagesErased(target, scratch)))
    {
        return WriteResult::FlashFailure;
    }
    const uint32_t sequence = previous.valid ? previous.sequence + 1u : 1u;
    std::copy(Magic.begin(), Magic.end(), current.begin());
    writeWord(current, SequenceOffset, sequence);
    writeWord(current, ChecksumOffset, crc32(current, current.size(), true));
    if (!NvmFlash::programPage(target, 0u, current))
    {
        return WriteResult::FlashFailure;
    }
    NvmFlash::readPage(target, 0u, scratch);
    if (scratch != current)
    {
        return WriteResult::FlashFailure;
    }

    // Leave the previous bank intact until the separately programmed commit.
    scratch.fill(0xFFu);
    scratch[0] = CommitMarker;
    static_cast<void>(NvmFlash::programPage(target, 1u, scratch));
    const Bank saved = readBank(target, scratch, legacy);
    return saved.valid && saved.sequence == sequence && scratch == current
        ? WriteResult::Stored : WriteResult::FlashFailure;
}
