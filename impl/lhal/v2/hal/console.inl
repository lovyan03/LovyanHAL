// SPDX-License-Identifier: MIT
#include "lhal/v2/hal/console.hpp"
#include "lhal/v2/hal/data.hpp"
#include "lhal/v2/hal/console/detail/output_text.hpp"
#include "lhal/v2/hal/runtime/runtime.hpp"
#include "lhal/v2/hal/uart/uart.hpp"

#include <atomic>
#include <cstdio>
#include <cstring>

#if LHAL_FRAMEWORK_HAS_ARDUINO
#include "../variants/frameworks/arduino/hal/console.inl"
#else
namespace lhal::v2::console::detail {
result_t<void> beginDefault()
{
    return {};
}

bool writeDefault(const uint8_t* bytes, size_t size, void*)
{
#if LHAL_FRAMEWORK_HAS_ESPIDF || LHAL_FRAMEWORK_HAS_POSIX || LHAL_FRAMEWORK_HAS_PICOSDK
    const auto written = std::fwrite(bytes, 1, size, stdout);
    return std::fflush(stdout) == 0 && written == size;
#else
    (void)bytes;
    (void)size;
    return false;
#endif
}

}  // namespace lhal::v2::console::detail
#endif

namespace lhal::v2::console {

namespace {
struct Output {
    bool (*writeBuiltin)(const uint8_t*, size_t, void*) = nullptr;
    OutputCallback callback                             = nullptr;
    void* context                                       = nullptr;
};

struct State {
    runtime::Mutex settings;
    runtime::Mutex writes;
    Output output;
};

std::atomic<bool> output_active{false};
std::atomic<void*> write_owner{nullptr};

State& state()
{
    static State instance;
    return instance;
}

bool ownsWrite()
{
    auto* owner = write_owner.load(std::memory_order_relaxed);
    return owner != nullptr && owner == runtime::currentTaskId();
}

class WriteOwner {
public:
    WriteOwner()
    {
        write_owner.store(runtime::currentTaskId(), std::memory_order_relaxed);
    }
    ~WriteOwner()
    {
        write_owner.store(nullptr, std::memory_order_relaxed);
    }
    WriteOwner(const WriteOwner&)            = delete;
    WriteOwner& operator=(const WriteOwner&) = delete;
};

void select(Output output)
{
    if (!detail::taskContext()) return;
    auto& s = state();
    runtime::MutexGuard guard{s.settings};
    s.output = output;
    output_active.store(output.writeBuiltin != nullptr || output.callback != nullptr, std::memory_order_relaxed);
}

Output activeOutput()
{
    auto& s = state();
    runtime::MutexGuard guard{s.settings};
    return s.output;
}

bool writeSink(const uint8_t* bytes, size_t size, void* context)
{
    auto& sink = *static_cast<data::Sink*>(context);
    while (size != 0) {
        auto lent = sink.reserve(size);
        if (!lent.has_value() || lent->size == 0 || lent->data == nullptr) return false;
        const auto count = std::min(lent->size, size);
        std::memcpy(lent->data, bytes, count);
        if (!sink.commit(count).has_value()) return false;
        bytes += count;
        size -= count;
    }
    return true;
}

bool writeUart(const uint8_t* bytes, size_t size, void* context)
{
    auto& accessor = *static_cast<uart::TxAccessor*>(context);
    if (!accessor.isBound() || !accessor.getConfig().configured()) return false;
    // A concurrent UART operation can emit output while it owns TX. Avoid
    // waiting for that owner with the console serialization lock held.
    bus::ScopedAccess access{accessor, bus::WaitFor::ms(0)};
    if (!access.has_value()) return false;
    const auto written  = accessor.write(bytes, size);
    const auto finished = access.finish();
    return written.has_value() && *written == size && finished.has_value();
}

}  // namespace

bool detail::taskContext()
{
#if LHAL_FRAMEWORK_HAS_FREERTOS && defined(ESP_PLATFORM)
    // Neither an ISR nor a task before the scheduler runs may take a blocking mutex.
    return !xPortInIsrContext() && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING &&
           runtime::currentTaskId() != nullptr;
#else
    return true;
#endif
}

bool detail::outputEnabled()
{
    return output_active.load(std::memory_order_relaxed) && taskContext();
}

result_t<void> begin()
{
    if (!detail::taskContext() || ownsWrite()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    runtime::MutexGuard guard{state().writes};
    WriteOwner owner;
    auto started = detail::beginDefault();
    if (started.has_value()) select({detail::writeDefault, nullptr, nullptr});
    return started;
}

void end()
{
    select({});
}

void setOutput(data::Sink& sink)
{
    select({writeSink, nullptr, &sink});
}

void setOutput(uart::TxAccessor& accessor)
{
    select({writeUart, nullptr, &accessor});
}

#if LHAL_FRAMEWORK_HAS_ARDUINO
void setOutput(Print& output)
{
    select({detail::writePrint, nullptr, &output});
}
#endif

void setOutput(OutputCallback callback, void* context)
{
    select({nullptr, callback, context});
}

bool detail::writeOutput(const uint8_t* bytes, size_t size)
{
    if (bytes == nullptr || size == 0 || !outputEnabled()) return false;
    auto output = activeOutput();
    if (output.writeBuiltin != nullptr) {
        if (ownsWrite()) return false;
        runtime::MutexGuard guard{state().writes};
        // The destination can change while a writer waits for the output lock.
        output = activeOutput();
        if (output.writeBuiltin != nullptr) {
            WriteOwner owner;
            return output.writeBuiltin(bytes, size, output.context);
        }
    }
    if (output.callback == nullptr) return false;
    output.callback(bytes, size, output.context);
    return true;
}

void write(const uint8_t* bytes, size_t size)
{
    (void)detail::writeOutput(bytes, size);
}

void print(const char* text)
{
    if (text == nullptr || !detail::outputEnabled()) return;
    write(reinterpret_cast<const uint8_t*>(text), std::strlen(text));
}

void printf(const char* format, ...)
{
    if (!detail::outputEnabled()) return;
    detail::OutputText text;
    va_list args;
    va_start(args, format);
    text.appendFormat(format, args);
    va_end(args);
    text.write();
}

}  // namespace lhal::v2::console
