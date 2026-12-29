// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_FREERTOS_HAL_RUNTIME_TASK_ID_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_FREERTOS_HAL_RUNTIME_TASK_ID_HPP

#if __has_include(<freertos/FreeRTOS.h>)

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace lhal::v2::variants::frameworks::freertos::hal::runtime {

/*!
  @brief Opaque identity of the calling task: its FreeRTOS handle.

  Value is meaningful for same-value comparison only (never
  dereferenced). ServiceRunner uses it to tell a self-call (add/remove
  issued from inside a service running on the runner's own task) from a
  foreign thread. Never null in a running task context.
 */
inline void* currentTaskId(void)
{
    return static_cast<void*>(xTaskGetCurrentTaskHandle());
}

}  // namespace lhal::v2::variants::frameworks::freertos::hal::runtime

#endif  // __has_include(<freertos/FreeRTOS.h>)

#endif
