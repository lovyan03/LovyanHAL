// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_FAKE_PICO_LOCK_CORE_H_
#define LHAL_TEST_FAKE_PICO_LOCK_CORE_H_

#include <cstdint>

#include "pico/time.h"

#ifndef lock_owner_id_t
#define lock_owner_id_t int32_t
#endif

#ifndef LOCK_INVALID_OWNER_ID
#define LOCK_INVALID_OWNER_ID (static_cast<lock_owner_id_t>(-1))
#endif

namespace lhal_fake_pico {

struct OwnerOverrideState {
    bool active           = false;
    lock_owner_id_t owner = LOCK_INVALID_OWNER_ID;
};

inline OwnerOverrideState& threadOwnerOverride()
{
    thread_local OwnerOverrideState s_state{};
    return s_state;
}

inline void setOwnerIdOverride(lock_owner_id_t owner)
{
    auto& st  = threadOwnerOverride();
    st.active = true;
    st.owner  = owner;
}

inline void clearOwnerIdOverride()
{
    auto& st  = threadOwnerOverride();
    st.active = false;
    st.owner  = LOCK_INVALID_OWNER_ID;
}

inline lock_owner_id_t getCallerOwnerId()
{
    const auto& st = threadOwnerOverride();
    if (st.active) {
        return st.owner;
    }
    return static_cast<lock_owner_id_t>(get_core_num());
}

}  // namespace lhal_fake_pico

#ifndef lock_get_caller_owner_id
#define lock_get_caller_owner_id() (::lhal_fake_pico::getCallerOwnerId())
#endif

#endif  // LHAL_TEST_FAKE_PICO_LOCK_CORE_H_
