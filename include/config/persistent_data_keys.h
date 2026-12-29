#pragma once

#include "app/nvm_store.h"

namespace DcmPersistentData
{
    inline constexpr uint16_t UdsDidDomain = 1u;
    inline constexpr uint16_t VinDid = 0xF190u;
    inline constexpr auto VinKey = NvmStore::makeKey(UdsDidDomain, VinDid);
    inline constexpr size_t VinSize = 17u;
    inline constexpr NvmStore::Store Store{{{0x44u, 0x56u, 0x49u, 0x01u}, VinKey, VinSize}};
}
