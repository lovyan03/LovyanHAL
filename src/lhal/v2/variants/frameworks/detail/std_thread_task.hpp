// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_DETAIL_STD_THREAD_TASK_HPP_
#define LHAL_V2_VARIANTS_FRAMEWORKS_DETAIL_STD_THREAD_TASK_HPP_

#include <cstddef>
#include <new>
#include <system_error>
#include <thread>

#include "../../../hal/error.hpp"
#include "thread_create_error.hpp"

namespace lhal::v2::variants::frameworks::detail {

/*!
  @brief std::thread-backed task satisfying the runtime::Task contract.

  Shared by every framework variant whose runtime runs tasks on std::thread.

  `name`, `stack_size`, `priority`, and `core` are accepted for API
  parity with FreeRTOS targets and ignored by this backend.
 */
class StdThreadTask {
public:
    using entry_fn_t = void (*)(void*);

    StdThreadTask(void) = default;
    ~StdThreadTask(void)
    {
        join();
    }
    StdThreadTask(const StdThreadTask&)            = delete;
    StdThreadTask& operator=(const StdThreadTask&) = delete;

    ::lhal::v2::result_t<void> start(entry_fn_t fn, void* arg, const char* name = nullptr, size_t stack_size = 4096,
                                     int priority = 1,
                                     int core     = -1 /* types::TASK_CORE_ANY; placement ignored by this backend */)
    {
        (void)name;
        (void)stack_size;
        (void)priority;
        (void)core;
        if (fn == nullptr) {
            return ::lhal::v2::make_unexpected(::lhal::v2::error::error_t::INVALID_ARGUMENT);
        }
        if (joinable()) {
            return ::lhal::v2::make_unexpected(::lhal::v2::error::error_t::INVALID_STATE);
        }
#if !defined(__cpp_exceptions)
        (void)arg;
        return ::lhal::v2::make_unexpected(::lhal::v2::error::error_t::UNSUPPORTED);
#else
        try {
            _thread = std::thread{fn, arg};
        } catch (const std::bad_alloc&) {
            return ::lhal::v2::make_unexpected(::lhal::v2::error::error_t::OUT_OF_RESOURCE);
        } catch (const std::system_error& e) {
            return ::lhal::v2::make_unexpected(
                ::lhal::v2::variants::frameworks::detail::mapThreadCreateError(e.code()));
        }
#endif
        return {};
    }

    void join(void)
    {
        if (_thread.joinable()) {
            _thread.join();
        }
    }

    bool joinable(void) const
    {
        return _thread.joinable();
    }

private:
    std::thread _thread;
};

}  // namespace lhal::v2::variants::frameworks::detail

#endif
