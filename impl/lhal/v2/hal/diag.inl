// SPDX-License-Identifier: MIT
#include "lhal/v2/hal/diag.hpp"
#include "lhal/v2/hal/console/detail/output_text.hpp"

namespace lhal::v2::diag::detail {

void defaultSink(const char* file, int line, const char* func, const char* fmt, va_list ap)
{
    if (!console::detail::outputEnabled()) return;
    console::detail::OutputText text;
    text.append("[D][%s:%d] %s(): ", file, line, func);
    text.appendFormat(fmt, ap);
    text.writeLine();
}

}  // namespace lhal::v2::diag::detail
