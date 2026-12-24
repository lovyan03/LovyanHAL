// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_DETAIL_BEGIN_RESULT_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ARDUINO_DETAIL_BEGIN_RESULT_HPP

#include <type_traits>

namespace lhal::v2::variants::frameworks::arduino::detail {

// Arduino cores disagree on the return type of TwoWire::begin() and SPIClass::begin():
// portable cores commonly return void, while Espressif cores return bool.
// A void-returning core has no failure signal; a value-returning core does.
template <typename Begin>
bool invokeBegin(Begin&& begin)
{
    if constexpr (std::is_void_v<decltype(begin())>) {
        begin();
        return true;
    } else {
        return static_cast<bool>(begin());
    }
}

}  // namespace lhal::v2::variants::frameworks::arduino::detail

#endif
