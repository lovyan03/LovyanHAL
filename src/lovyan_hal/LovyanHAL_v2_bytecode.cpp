// SPDX-License-Identifier: MIT

#include "../LovyanHAL.hpp"
#include "../../impl/lhal/hal/v2/bytecode/bytecode.inl"

// Per-TU strong provider anchor to prevent silent cross-provider partial extraction.
extern "C" const uint32_t lhal_if_v2_bytecode_anchor = 0x4C48414Cu;  // "LHAL"
