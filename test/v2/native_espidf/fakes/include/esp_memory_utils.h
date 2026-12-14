// SPDX-License-Identifier: MIT
#pragma once

// Host stand-in for the SDK's address classification. Host memory plays
// internal RAM. Whether DMA may read it in place is a test switch: off by
// default so drivers keep their copy paths, on to reach a zero-copy path.

namespace lhal_hostharness {
inline const void* externalMemory = nullptr;
inline bool dmaCapableMemory      = false;
}  // namespace lhal_hostharness

inline bool esp_ptr_dma_capable(const void* p)
{
    return p != nullptr && lhal_hostharness::dmaCapableMemory;
}

inline bool esp_ptr_internal(const void* p)
{
    return p != nullptr && p != lhal_hostharness::externalMemory;
}
