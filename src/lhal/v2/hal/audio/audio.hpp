// SPDX-License-Identifier: MIT
//
// Platform-independent audio entry header.
#ifndef LHAL_V2_HAL_AUDIO_AUDIO_HPP_
#define LHAL_V2_HAL_AUDIO_AUDIO_HPP_

#include "../../../../lhal_if/v2/audio/input.hpp"
#include "../../../../lhal_if/v2/audio/output.hpp"
#include "i2s_audio.hpp"
#include "memory_audio.hpp"
#include "pa_switch.hpp"
#include "pdm_audio.hpp"

namespace lhal::v2::audio {

using lhal_if::v2::AudioInHandle;
using lhal_if::v2::AudioInSession;
using lhal_if::v2::AudioOutHandle;
using lhal_if::v2::AudioOutSession;

}  // namespace lhal::v2::audio

#endif  // LHAL_V2_HAL_AUDIO_AUDIO_HPP_
