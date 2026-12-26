// SPDX-License-Identifier: MIT
#pragma once

#include "../../../../lhal_if/v2/image/display.h"
#include "../data.hpp"
#include "detail.hpp"

namespace lhal::v2::display::detail {

// Same-build only. Providers validate the display generation on every call.
// startStream borrows a native-format source until pumpBusy or waitStep
// reports completion. Check lastError after completion before reusing it.
inline constexpr uint32_t kPrivateDeferredStreamExtId = LHAL_IF_V2_DISPLAY_EXT_PRIVATE_BASE + 1u;
static_assert(kPrivateDeferredStreamExtId >= LHAL_IF_V2_DISPLAY_EXT_PRIVATE_BASE &&
              kPrivateDeferredStreamExtId <= LHAL_IF_V2_DISPLAY_EXT_PRIVATE_END);
static_assert(kPrivateDisplayAsyncQueueExtId >= LHAL_IF_V2_DISPLAY_EXT_PRIVATE_BASE &&
              kPrivateDisplayAsyncQueueExtId <= LHAL_IF_V2_DISPLAY_EXT_PRIVATE_END &&
              kPrivateDisplayAsyncQueueExtId != kPrivateDeferredStreamExtId);

struct DeferredStreamExt {
    memory::Allocator* (*allocator)(void*, uint64_t) noexcept;
    lhal_if_v2_status_t (*startStream)(void*, uint64_t, const lhal_if_v2_image_rect_t&, data::Source&, size_t) noexcept;
    bool (*pumpBusy)(void*, uint64_t) noexcept;
    result_t<bool> (*waitStep)(void*, uint64_t) noexcept;
    lhal_if_v2_status_t (*lastError)(void*, uint64_t) noexcept;
};

}  // namespace lhal::v2::display::detail
