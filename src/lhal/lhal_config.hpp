// SPDX-License-Identifier: MIT
//
// Compile-time configuration for LHAL.
//
// Macro taxonomy across the tree — a name tells you who owns it:
//
//   1. Version/ABI inline-namespace switches (LHAL_V0_INLINE / LHAL_V2_INLINE).
//      A grandfathered category of their own, NOT covered by the conventions
//      below: they pick which `lhal::vN` is the `inline namespace` (so
//      `lhal::Foo` resolves to `vN::Foo`). Only one may be inline at a time
//      (both inline makes `lhal::Foo` ambiguous = a build error). The switch
//      affects ABI, so flip it all at once at a major release boundary.
//      e.g. `-DLHAL_V0_INLINE=0 -DLHAL_V2_INLINE=1`.
//
//   2. Supported behavior inputs use `LHAL_CONFIG_<area>_<knob>`. The rule:
//        - The LHAL_CONFIG_ prefix marks a user-overridable INPUT; internal
//          derived macros (LHAL_FRAMEWORK_HAS_*, LHAL_VARIANT_*, ...) never
//          use it, so a name tells input from library-computed output.
//        - Value-based, never definedness-based: every knob is `#ifndef`+default
//          and read by VALUE (0/1 for flags), so `-D...=0` always disables.
//          (A `#if defined(X)` knob silently ignores `=0` — that footgun is out.)
//        - A boolean value of 1 reads as an affirmative proposition; CONFIG
//          names do not use USE_/DISABLE_/NO_.
//
//   3. Unsupported diagnostic inputs use `LHAL_DEBUG_<area>_<knob>` and are
//      cataloged in configuration.md. They include value-based boolean switches
//      and dependent parameters such as marker pins. `NO_` is allowed here for
//      explicit A/B fault injection.
//
//   4. Library-computed public macros are read-only outputs. Implementation-only
//      helpers use `LHAL_DETAIL_*_`; local harness controls use `LHAL_TEST_*`,
//      `LHAL_EXAMPLE_*`, or `LHAL_HIL_*` and are not library configuration.
//
//   Defaults for input families are co-located with the subsystem that reads
//   them; cross-cutting defaults live here. The catalogs and ownership rules are
//   in spec/design/configuration.md.

#ifndef LHAL_CONFIG_HPP_
#define LHAL_CONFIG_HPP_

#ifndef LHAL_V2_INLINE
#define LHAL_V2_INLINE 1
#endif

#if LHAL_V2_INLINE
#define LHAL_INLINE_V2 inline
#else
#define LHAL_INLINE_V2
#endif

// Cross-cutting behavior knobs (see the convention note above). Subsystem-local
// knobs live next to the code that consumes them; the public catalog lists their
// defaults and definition locations.
#ifndef LHAL_CONFIG_MEMORY_TEMP_BLOCK_SIZE_BYTES
#define LHAL_CONFIG_MEMORY_TEMP_BLOCK_SIZE_BYTES 256
#endif

#ifndef LHAL_CONFIG_MEMORY_TEMP_BLOCK_COUNT
#define LHAL_CONFIG_MEMORY_TEMP_BLOCK_COUNT 32
#endif

// Diagnostic counters for temp-pool fallback and search misses (unsupported).
#ifndef LHAL_DEBUG_MEMORY_TEMP_STATS
#define LHAL_DEBUG_MEMORY_TEMP_STATS 0
#endif

// Per-kind variant selection. NONE means "no override": retain the ordered
// first-hit default. The selected provider remains available through the
// read-only LHAL_V2_SELECTED_VARIANT_<KIND> output macros.
#ifndef LHAL_CONFIG_VARIANT_RUNTIME
#define LHAL_CONFIG_VARIANT_RUNTIME LHAL_V2_VARIANT_ID_NONE
#endif

#ifndef LHAL_CONFIG_VARIANT_RUNTIME_MUTEX
#define LHAL_CONFIG_VARIANT_RUNTIME_MUTEX LHAL_V2_VARIANT_ID_NONE
#endif

#ifndef LHAL_CONFIG_VARIANT_RUNTIME_TASK
#define LHAL_CONFIG_VARIANT_RUNTIME_TASK LHAL_V2_VARIANT_ID_NONE
#endif

#ifndef LHAL_CONFIG_VARIANT_RUNTIME_EVENT
#define LHAL_CONFIG_VARIANT_RUNTIME_EVENT LHAL_V2_VARIANT_ID_NONE
#endif

#ifndef LHAL_CONFIG_VARIANT_GPIO
#define LHAL_CONFIG_VARIANT_GPIO LHAL_V2_VARIANT_ID_NONE
#endif

#ifndef LHAL_CONFIG_VARIANT_I2C
#define LHAL_CONFIG_VARIANT_I2C LHAL_V2_VARIANT_ID_NONE
#endif

#ifndef LHAL_CONFIG_VARIANT_SPI
#define LHAL_CONFIG_VARIANT_SPI LHAL_V2_VARIANT_ID_NONE
#endif

#ifndef LHAL_CONFIG_VARIANT_I2S
#define LHAL_CONFIG_VARIANT_I2S LHAL_V2_VARIANT_ID_NONE
#endif

#ifndef LHAL_CONFIG_VARIANT_PDM
#define LHAL_CONFIG_VARIANT_PDM LHAL_V2_VARIANT_ID_NONE
#endif

#ifndef LHAL_CONFIG_VARIANT_UART
#define LHAL_CONFIG_VARIANT_UART LHAL_V2_VARIANT_ID_NONE
#endif

#if defined(__cplusplus)
namespace lhal {
namespace v2 {
namespace variants {
}
}  // namespace v2
}  // namespace lhal
#endif

// Set consistently in every translation unit. Stream IDs start at zero.
#ifndef LHAL_CONFIG_MUX_MAX_STREAMS
#define LHAL_CONFIG_MUX_MAX_STREAMS 16
#endif
// Limits receive queue depth and advertised credit. BlockSource keeps its fixed 32-entry array.
#ifndef LHAL_CONFIG_MUX_STREAM_MAX_BLOCKS
#define LHAL_CONFIG_MUX_STREAM_MAX_BLOCKS 32
#endif

#endif  // LHAL_CONFIG_HPP_
