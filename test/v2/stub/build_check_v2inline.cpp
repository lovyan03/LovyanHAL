// SPDX-License-Identifier: MIT
// Build check for the LHAL_V2_INLINE flip path.
//
// Used by check_native_v2inline env, which builds with
// -DLHAL_V0_INLINE=0 -DLHAL_V2_INLINE=1. Under that combination, the
// inline namespace forward declaration in LovyanHAL.hpp should make
// lovyan::hal::error::error_t resolve to lhal::v2::error::error_t (= the
// "default = v2" deprecation-flip scenario).
//
// Also verifies the mutually-exclusive guard in lhal/lhal_config.hpp by
// relying on the macro defines having been validated at include time.
#include <LovyanHAL.hpp>

#include <type_traits>

#if LHAL_V2_INLINE
static_assert(std::is_same<lovyan::hal::error::error_t, lhal::v2::error::error_t>::value,
              "LHAL_V2_INLINE=1 but lovyan::hal::error::error_t did not resolve to v2");
static_assert(std::is_same<lovyan::hal::result_t<void>, lhal::v2::result_t<void>>::value,
              "LHAL_V2_INLINE=1 but lovyan::hal::result_t did not resolve to v2");
#endif

// Invariant: explicit v2 access always works, independent of which
// generation is inline.
static_assert(std::is_same<lhal::v2::error::error_t, lhal::v2::error::error_t>::value,
              "v2 explicit namespace access broken");

#ifndef PIO_UNIT_TESTING
int main()
{
    return 0;
}
#endif
