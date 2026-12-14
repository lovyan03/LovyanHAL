// SPDX-License-Identifier: MIT
#ifndef LHAL_CONSOLE_HPP_
#define LHAL_CONSOLE_HPP_

#include "error.hpp"

#include <cstddef>
#include <cstdint>

namespace lhal::v2 {
namespace data {
class Sink;
}
namespace uart {
struct TxAccessor;
}

/*! @namespace lhal::v2::console
    @brief Application display output and lifecycle for leveled logs.
    @note Use task context. ESP FreeRTOS drops output and ignores output
          changes from an ISR or while the scheduler is inactive. On stub
          mutex runtimes, call console and logging from one task only. */
namespace console {

/*! @brief Byte callback invoked outside the console's output locks.
    The caller may hold bus or access locks. Do not access the emitting bus
    or wait for another task to do so. The buffer is borrowed for the call. */
using OutputCallback = void (*)(const uint8_t* bytes, size_t size, void* context);

/*!
    @brief Enable output and select the platform default.
    @return Success, UNSUPPORTED if the default is unavailable, IO_ERROR if it cannot
            be started, or INVALID_STATE in interrupt or inactive scheduler context
            or during a recursive call from a built-in output on this task.
 */
result_t<void> begin();
/*! @brief Disable new display and log output. The output device stays open.
    @note Output already in progress may finish. ESP FreeRTOS ignores this call
          from an ISR or while the scheduler is inactive. */
void end();

/*! @brief Send exactly the supplied byte range on a best-effort basis, including any NUL bytes. */
void write(const uint8_t* bytes, size_t size);
/*! @brief Send a NUL-terminated string verbatim without appending a newline.
    @param text Plain text to send. A null or empty string produces no output.
    @note Use this for plain text to prevent literal `%` characters from being interpreted as format specifiers. */
void print(const char* text);
/*! @brief Format application text using printf syntax. Add newlines in the format as needed. */
#if defined(__GNUC__) || defined(__clang__)
__attribute__((format(printf, 1, 2)))
#endif
void printf(const char* format, ...);

/*! @brief Enable output through a borrowed data sink.
    @note Keep the sink alive until any in-flight output has completed. */
void setOutput(data::Sink& sink);
/*! @brief Enable output through a dedicated, bound and configured UART TX accessor.
    @note Keep the accessor alive until any in-flight output has completed. */
void setOutput(uart::TxAccessor& accessor);
/*! @brief Enable output through a byte callback and borrowed context, or disable it with nullptr.
    @note Like all setOutput overloads, ESP FreeRTOS ignores this call from an ISR
          or while the scheduler is inactive. */
void setOutput(OutputCallback callback, void* context = nullptr);

}  // namespace console
}  // namespace lhal::v2
#endif
