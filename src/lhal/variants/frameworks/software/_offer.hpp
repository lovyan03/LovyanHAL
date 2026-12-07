// SPDX-License-Identifier: MIT
// clang-format off
//
// Software variant: bit-banged HAL implementations on top of the
// abstract pin interface. Always available; flat-injected as a fallback
// when no hardware variant offers the same HAL kind.
//
// No include guard / #pragma once: the HAL entry header re-includes this during
// variant scanning. Consumption rules: _macro/offer_all.inl.

#define LHAL_VARIANT_CURRENT_ALIAS_   software
#define LHAL_VARIANT_CURRENT_BASE_NS_ variants::frameworks::software
#define LHAL_VARIANT_CURRENT_ID_      LHAL_V2_VARIANT_ID_FRAMEWORK_SOFTWARE
#define LHAL_VARIANT_CURRENT_HAS_HAL_I2C_ 1
#define LHAL_VARIANT_CURRENT_HAS_HAL_SPI_ 1
// clang-format on
