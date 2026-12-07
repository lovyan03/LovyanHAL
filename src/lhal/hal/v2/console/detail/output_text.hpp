// SPDX-License-Identifier: MIT
#ifndef LHAL_DETAIL_OUTPUT_TEXT_HPP_
#define LHAL_DETAIL_OUTPUT_TEXT_HPP_

#include "../../console.hpp"

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

#ifndef LHAL_CONFIG_LOG_LINE_MAX
#define LHAL_CONFIG_LOG_LINE_MAX 128
#endif

namespace lhal::v2::console::detail {

bool taskContext();
bool outputEnabled();
bool writeOutput(const uint8_t* bytes, size_t size);

class OutputText {
public:
    OutputText() = default;
    ~OutputText()
    {
        if (_buffer != _stack) std::free(_buffer);
    }
    OutputText(const OutputText&)            = delete;
    OutputText& operator=(const OutputText&) = delete;

#if defined(__GNUC__) || defined(__clang__)
    __attribute__((format(printf, 2, 3)))
#endif
    void
    append(const char* format, ...)
    {
        va_list args;
        va_start(args, format);
        appendFormat(format, args);
        va_end(args);
    }

    void appendFormat(const char* format, va_list args)
    {
        if (format == nullptr) return;
        va_list copy;
        va_copy(copy, args);
        int count = std::vsnprintf(_buffer + _size, _capacity - _size, format, copy);
        va_end(copy);
        if (count < 0) {
            _buffer[_size] = '\0';
            return;
        }
        const auto length = static_cast<size_t>(count);
        if (length >= _capacity - _size && tryGrow(length)) {
            va_copy(copy, args);
            count = std::vsnprintf(_buffer + _size, _capacity - _size, format, copy);
            va_end(copy);
            if (count < 0) {
                _buffer[_size] = '\0';
                return;
            }
        }
        _size += std::min(static_cast<size_t>(count), _capacity - _size - 1);
    }

    const char* data() const
    {
        return _buffer;
    }
    size_t size() const
    {
        return _size;
    }

    bool write() const
    {
        return writeOutput(reinterpret_cast<const uint8_t*>(_buffer), _size);
    }

    bool writeLine(bool single_line = false)
    {
        if (single_line) {
            // Keep one record on a single output line, even with multiline input.
            while (_size != 0 && (_buffer[_size - 1] == '\r' || _buffer[_size - 1] == '\n')) --_size;
            for (size_t i = 0; i < _size; ++i) {
                if (_buffer[i] == '\r' || _buffer[i] == '\n') _buffer[i] = ' ';
            }
        }
        _buffer[_size++] = '\n';
        return write();
    }

private:
    bool tryGrow(size_t append_size)
    {
        if (append_size >= std::numeric_limits<size_t>::max() - _size) return false;
        const size_t capacity = _size + append_size + 1;
        auto* buffer          = static_cast<char*>(std::malloc(capacity));
        if (buffer == nullptr) return false;
        std::memcpy(buffer, _buffer, _size);
        if (_buffer != _stack) std::free(_buffer);
        _buffer   = buffer;
        _capacity = capacity;
        return true;
    }

    static_assert(LHAL_CONFIG_LOG_LINE_MAX >= 2, "Output buffer must hold at least two bytes");
    char _stack[LHAL_CONFIG_LOG_LINE_MAX]{0};
    char* _buffer    = _stack;
    size_t _capacity = sizeof(_stack);
    size_t _size     = 0;
};

}  // namespace lhal::v2::console::detail
#endif
