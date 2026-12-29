// SPDX-License-Identifier: MIT
#pragma once
#include "../auto_detect.hpp"
#include "../board.hpp"
#ifdef ESP_PLATFORM
#include <sdkconfig.h>
#endif
#if defined(CONFIG_IDF_TARGET_ESP32)
#include "esp32/core.hpp"
#include "esp32/core2.hpp"
namespace lhal::v2::boards::m5stack {
using Candidates = BoardList<Core2, CoreStack>;
}
#elif defined(CONFIG_IDF_TARGET_ESP32S3)
#include "esp32s3/cores3.hpp"
#include "esp32s3/stopwatch.hpp"
namespace lhal::v2::boards::m5stack {
using Candidates = BoardList<CoreS3, StopWatch>;
}
#elif defined(CONFIG_IDF_TARGET_ESP32P4)
#include "esp32p4/corep4x.hpp"
#include "esp32p4/tab5.hpp"
namespace lhal::v2::boards::m5stack {
using Candidates = BoardList<CoreP4X, Tab5>;
}
#else
namespace lhal::v2::boards::m5stack {
using Candidates = BoardList<>;
}
#endif

namespace lhal::v2::boards::m5stack {
using AutoBoard = lhal::v2::boards::AutoBoard<Candidates>;
}
