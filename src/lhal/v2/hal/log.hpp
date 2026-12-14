// SPDX-License-Identifier: MIT
#ifndef LHAL_LOG_HPP_
#define LHAL_LOG_HPP_

#include <cstddef>
#include <cstdint>

#ifndef LHAL_CONFIG_LOG_LEVEL
#define LHAL_CONFIG_LOG_LEVEL 3
#endif

#ifndef LHAL_CONFIG_LOG_LOCATION
#define LHAL_CONFIG_LOG_LOCATION 0
#endif

/*! @namespace lhal::v2::log
    @brief Level filtering and record handling for the LHAL logging macros. */
namespace lhal::v2::log {

/*! @brief Log levels in increasing order of verbosity. */
enum class Level : uint8_t {
    None,     ///< Disable all log levels.
    Error,    ///< Failures that warrant attention.
    Warn,     ///< Degraded or unexpected conditions.
    Info,     ///< Normal progress and state.
    Debug,    ///< Details for diagnosis.
    Verbose,  ///< The most detailed output.
};

static_assert(LHAL_CONFIG_LOG_LEVEL >= 0 && LHAL_CONFIG_LOG_LEVEL <= 5, "Log level must be in the range 0..5");

/*! @brief Borrowed log record before default line formatting. */
struct Record {
    Level level;          ///< Severity of the message.
    const char* tag;      ///< NUL-terminated source tag.
    const char* message;  ///< Formatted message, with a NUL at index size.
    size_t size;          ///< Message length, including any embedded NUL bytes.
    const char* file;     ///< Source file when location capture is enabled, otherwise nullptr.
    int line;             ///< Source line when location capture is enabled, otherwise zero.
};

/*! @brief Record callback invoked outside the logging infrastructure's locks.
    The caller may hold bus or access locks. Do not access the emitting bus
    or wait for another task to do so. Record data is borrowed for the call. */
using RecordHandler = void (*)(const Record& record, void* context);

/*! @brief Set the runtime verbosity within the levels compiled into the caller. */
void setLevel(Level level);
/*! @brief Get the requested runtime verbosity. */
Level level();
/*! @brief Use a custom record callback and borrowed context, or restore the default with nullptr.
    @note ESP FreeRTOS ignores this call from an ISR or while the scheduler is
          inactive. With a stub mutex, configure and emit logs from one task. */
void setRecordHandler(RecordHandler handler, void* context = nullptr);

namespace detail {
bool enabled(Level level);
#if defined(__GNUC__) || defined(__clang__)
__attribute__((format(printf, 5, 6)))
#endif
bool emit(Level level, const char* file, int line, const char* tag, const char* format, ...);
}  // namespace detail

}  // namespace lhal::v2::log

#if LHAL_CONFIG_LOG_LOCATION
#define LHAL_DETAIL_LOG_LOCATION __FILE__, __LINE__
#else
#define LHAL_DETAIL_LOG_LOCATION nullptr, 0
#endif

#define LHAL_DETAIL_TRY_LOG(LEVEL, ...)                                          \
    (static_cast<int>(::lhal::v2::log::Level::LEVEL) <= LHAL_CONFIG_LOG_LEVEL && \
     ::lhal::v2::log::detail::enabled(::lhal::v2::log::Level::LEVEL) &&          \
     ::lhal::v2::log::detail::emit(::lhal::v2::log::Level::LEVEL, LHAL_DETAIL_LOG_LOCATION, __VA_ARGS__))

#define LHAL_DETAIL_LOG(LEVEL, ...)                    \
    do {                                               \
        (void)LHAL_DETAIL_TRY_LOG(LEVEL, __VA_ARGS__); \
    } while (0)

#define LHAL_LOGE(...) LHAL_DETAIL_LOG(Error, __VA_ARGS__)
#define LHAL_LOGW(...) LHAL_DETAIL_LOG(Warn, __VA_ARGS__)
#define LHAL_LOGI(...) LHAL_DETAIL_LOG(Info, __VA_ARGS__)
#define LHAL_LOGD(...) LHAL_DETAIL_LOG(Debug, __VA_ARGS__)
#define LHAL_LOGV(...) LHAL_DETAIL_LOG(Verbose, __VA_ARGS__)

#endif
