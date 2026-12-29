#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace NvmStore
{
    using Key = uint32_t;

    constexpr Key makeKey(uint16_t domain, uint16_t item)
    {
        return (static_cast<Key>(domain) << 16u) | static_cast<Key>(item);
    }

    enum class WriteResult : uint8_t
    {
        Stored,
        InvalidArgument,
        InsufficientSpace,
        FlashFailure
    };

    // Optional source format for earlier firmware with one fixed-size value.
    // It used [magic/version, little-endian sequence, value, CRC32].
    struct LegacySingleValue
    {
        std::array<uint8_t, 4u> magic{};
        Key key = 0u;
        size_t size = 0u;
    };

    class Store
    {
    public:
        static constexpr size_t MaximumValueSize = 239u;

        explicit constexpr Store(LegacySingleValue legacyFormat = {})
            : legacy(legacyFormat)
        {
        }

        // Reads an exact-length value. Leave the output untouched on failure.
        bool read(Key key, uint8_t *data, size_t size) const;
        // Foreground only. The caller must hold the ECU's flash-write inhibit.
        WriteResult write(Key key, const uint8_t *data, size_t size) const;

    private:
        LegacySingleValue legacy;
    };
}
