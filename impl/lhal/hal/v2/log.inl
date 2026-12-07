// SPDX-License-Identifier: MIT
#include "lhal/hal/v2/log.hpp"
#include "lhal/hal/v2/console/detail/output_text.hpp"
#include "lhal/hal/v2/runtime/runtime.hpp"

#include <atomic>

namespace lhal::v2::log {

namespace {
std::atomic<Level> log_level{Level::Info};

struct Handler {
    RecordHandler fn = nullptr;
    void* context    = nullptr;
};

struct HandlerState {
    runtime::Mutex mutex;
    Handler handler;
};

HandlerState& handlers()
{
    static HandlerState state;
    return state;
}

char letter(Level level)
{
    switch (level) {
        case Level::Error:
            return 'E';
        case Level::Warn:
            return 'W';
        case Level::Info:
            return 'I';
        case Level::Debug:
            return 'D';
        case Level::Verbose:
            return 'V';
        case Level::None:
            return '?';
    }
    return '?';
}
}  // namespace

void setLevel(Level value)
{
    log_level.store(value, std::memory_order_relaxed);
}

Level level()
{
    return log_level.load(std::memory_order_relaxed);
}

void setRecordHandler(RecordHandler handler, void* context)
{
    if (!console::detail::taskContext()) return;
    auto& state = handlers();
    runtime::MutexGuard guard{state.mutex};
    state.handler = {handler, context};
}

bool detail::enabled(Level requested)
{
    return requested <= level() && console::detail::outputEnabled();
}

bool detail::emit(Level requested, const char* file, int line, const char* tag, const char* format, ...)
{
    if (!enabled(requested)) return false;

    Handler handler;
    {
        auto& state = handlers();
        runtime::MutexGuard guard{state.mutex};
        handler = state.handler;
    }

    console::detail::OutputText text;
    const auto* record_tag = tag != nullptr ? tag : "";
    if (handler.fn == nullptr) {
        text.append("[%c][%s]", letter(requested), record_tag);
        if (file != nullptr) text.append("[%s:%d]", file, line);
        text.append(" ");
    }
    va_list args;
    va_start(args, format);
    text.appendFormat(format, args);
    va_end(args);
    if (handler.fn != nullptr) {
        if (!console::detail::outputEnabled()) return false;
        handler.fn({requested, record_tag, text.data(), text.size(), file, line}, handler.context);
        return true;
    }
    return text.writeLine(true);
}

}  // namespace lhal::v2::log
