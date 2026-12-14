// SPDX-License-Identifier: MIT

#include "../../LovyanHAL_v2.hpp"
#include "../../../impl/lhal/v2/hal/bytecode/bytecode.inl"

// Per-TU strong provider anchor to prevent silent cross-provider partial extraction.
extern "C" const uint32_t lhal_if_v2_bytecode_anchor = 0x4C48414Cu;  // "LHAL"
