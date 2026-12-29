#include "app/nvm_store.h"
#include "config/persistent_data_keys.h"
#include "drivers/nvm_flash.h"
#include "nvm_flash_model.h"

#include <algorithm>
#include <iostream>

namespace
{
    unsigned int checks = 0u;
    unsigned int failures = 0u;
    constexpr NvmStore::Key SettingKey = NvmStore::makeKey(2u, 0x1234u);
    constexpr NvmStore::Key DiagnosticKey = NvmStore::makeKey(1u, 0x1234u);
    using NvmStore::WriteResult;

    void expect(bool condition, const char *description)
    {
        ++checks;
        if (!condition)
        {
            ++failures;
            std::cerr << "FAIL: " << description << '\n';
        }
    }

    template<size_t Size>
    bool matches(const NvmStore::Store &store, NvmStore::Key key, const std::array<uint8_t, Size> &value)
    {
        std::array<uint8_t, Size> readback{};
        return store.read(key, readback.data(), readback.size()) && value == readback;
    }

    void sharedKeys()
    {
        NvmFlashModel::reset();
        const NvmStore::Store store;
        const std::array<uint8_t, 3u> settings{0x01u, 0x00u, 0xFFu};
        const std::array<uint8_t, 2u> diagnostic{0xBAu, 0xBEu};
        const std::array<uint8_t, 5u> updated{0x02u, 0x00u, 0x10u, 0xFFu, 0x44u};
        std::array<uint8_t, 2u> untouched{0xFFu, 0xFFu};
        expect(!store.read(SettingKey, untouched.data(), untouched.size()), "erased flash has no entries");
        expect(store.write(SettingKey, settings.data(), settings.size()) == WriteResult::Stored &&
               store.write(DiagnosticKey, diagnostic.data(), diagnostic.size()) == WriteResult::Stored,
               "a diagnostic value and an application setting can share a store");
        expect(matches(store, SettingKey, settings) && matches(store, DiagnosticKey, diagnostic),
               "domains distinguish the same item number");
        expect(!store.read(SettingKey, untouched.data(), untouched.size()) &&
               untouched == std::array<uint8_t, 2u>{0xFFu, 0xFFu}, "wrong read length leaves output untouched");
        expect(store.write(SettingKey, updated.data(), updated.size()) == WriteResult::Stored &&
               matches(store, SettingKey, updated) && matches(store, DiagnosticKey, diagnostic),
               "growing an entry preserves its neighbour");
        expect(store.write(SettingKey, settings.data(), settings.size()) == WriteResult::Stored &&
               matches(store, SettingKey, settings) && matches(store, DiagnosticKey, diagnostic),
               "shrinking an entry preserves its neighbour");
        const size_t writes = NvmFlashModel::programCalls;
        expect(store.write(SettingKey, settings.data(), settings.size()) == WriteResult::Stored &&
               NvmFlashModel::programCalls == writes, "unchanged value avoids programming");
        expect(store.write(SettingKey, nullptr, settings.size()) == WriteResult::InvalidArgument &&
               store.write(SettingKey, settings.data(), 0u) == WriteResult::InvalidArgument &&
               store.write(0u, settings.data(), settings.size()) == WriteResult::InvalidArgument,
               "invalid inputs are rejected");

        NvmFlashModel::reset();
        const std::array<uint8_t, NvmStore::Store::MaximumValueSize> fullValue{};
        expect(store.write(SettingKey, fullValue.data(), fullValue.size()) == WriteResult::Stored &&
               matches(store, SettingKey, fullValue), "one maximum-size value fits exactly");
        expect(store.write(DiagnosticKey, diagnostic.data(), diagnostic.size()) == WriteResult::InsufficientSpace &&
               NvmFlashModel::programCalls == 2u && matches(store, SettingKey, fullValue),
               "capacity failure leaves the stored value intact");
    }

    void interruptedCommit()
    {
        NvmFlashModel::reset();
        const NvmStore::Store store;
        const std::array<uint8_t, 1u> first{0xABu};
        const std::array<uint8_t, 1u> second{0xCDu};
        const std::array<uint8_t, 1u> updated{0xEFu};
        expect(store.write(SettingKey, first.data(), first.size()) == WriteResult::Stored &&
               store.write(DiagnosticKey, second.data(), second.size()) == WriteResult::Stored,
               "two committed keys establish a baseline");
        NvmFlashModel::failErase = true;
        expect(store.write(SettingKey, updated.data(), updated.size()) == WriteResult::FlashFailure &&
               matches(store, SettingKey, first) && matches(store, DiagnosticKey, second),
               "interrupted inactive-sector erase preserves both keys");
        NvmFlashModel::failErase = false;
        NvmFlashModel::failProgramCall = NvmFlashModel::programCalls + 1u;
        expect(store.write(SettingKey, updated.data(), updated.size()) == WriteResult::FlashFailure &&
               matches(store, SettingKey, first) && matches(store, DiagnosticKey, second),
               "interrupted record page program preserves both keys");
        NvmFlashModel::failProgramCall = NvmFlashModel::programCalls + 2u;
        expect(store.write(SettingKey, updated.data(), updated.size()) == WriteResult::FlashFailure &&
               matches(store, SettingKey, first) && matches(store, DiagnosticKey, second),
               "a torn commit marker preserves both keys");
        expect(store.write(SettingKey, updated.data(), updated.size()) == WriteResult::Stored &&
               matches(store, SettingKey, updated) && matches(store, DiagnosticKey, second),
               "retry commits the updated snapshot");
        NvmFlash::Page damaged{};
        damaged.fill(0xFFu);
        damaged[8] = 0x00u;
        damaged[9] = 0x00u;
        damaged[10] = 0x00u;
        damaged[11] = 0x00u;
        expect(NvmFlash::programPage(0u, 0u, damaged) &&
               matches(store, SettingKey, first) && matches(store, DiagnosticKey, second),
               "newest bank checksum corruption recovers the previous snapshot");
    }

    void oldRecordCompatibility()
    {
        NvmFlashModel::reset();
        // Exact bytes from the previous firmware's VIN-only format, CRC32 included.
        constexpr std::array<uint8_t, 29u> oldRecord{
            0x44u, 0x56u, 0x49u, 0x01u, 0x25u, 0x00u, 0x00u, 0x00u,
            0x31u, 0x4Du, 0x38u, 0x47u, 0x44u, 0x4Du, 0x39u, 0x41u, 0x58u,
            0x4Bu, 0x50u, 0x30u, 0x34u, 0x32u, 0x37u, 0x38u, 0x38u,
            0x5Du, 0xC4u, 0x63u, 0x16u};
        constexpr std::array<uint8_t, DcmPersistentData::VinSize> vin{
            '1', 'M', '8', 'G', 'D', 'M', '9', 'A', 'X', 'K', 'P', '0', '4', '2', '7', '8', '8'};
        NvmFlash::Page page{};
        page.fill(0xFFu);
        std::copy(oldRecord.begin(), oldRecord.end(), page.begin());
        expect(NvmFlash::programPage(1u, 0u, page), "seed an old data page");
        page.fill(0xFFu);
        page[0] = 0xA5u;
        expect(NvmFlash::programPage(1u, 1u, page), "seed an old commit marker");
        const auto &store = DcmPersistentData::Store;
        expect(matches(store, DcmPersistentData::VinKey, vin) && NvmFlashModel::programCalls == 2u,
               "boot reads an old committed VIN without writing flash");
        const std::array<uint8_t, 2u> setting{0x16u, 0xFDu};
        expect(store.write(SettingKey, setting.data(), setting.size()) == WriteResult::Stored,
               "a new key migrates the snapshot on commit");
        const NvmStore::Store keyedFormatOnly;
        expect(matches(keyedFormatOnly, DcmPersistentData::VinKey, vin) &&
               matches(keyedFormatOnly, SettingKey, setting),
               "the new format contains the existing VIN and the additional setting");
    }
}

int main()
{
    sharedKeys();
    interruptedCommit();
    oldRecordCompatibility();
    std::cout << "NVM store checks: " << checks << "; failures: " << failures << '\n';
    return failures == 0u ? 0 : 1;
}
