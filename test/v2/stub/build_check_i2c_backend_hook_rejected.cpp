// SPDX-License-Identifier: MIT
// Expected compile failure. Concrete provider hooks are protected seams reached
// only through the checked i2c::IBus facade. The driver loops over every
// provider/hook combination visible in a plain host build (software, remote);
// arduino/espidf headers are not host-compilable, so their hook access is
// enforced structurally by .github/scripts/check-spec-api.py instead.
#include <LovyanHAL_remote.hpp>

#ifndef LHAL_CHECK_PROVIDER
#define LHAL_CHECK_PROVIDER Bus_software
#endif
#ifndef LHAL_CHECK_HOOK
#define LHAL_CHECK_HOOK transferBackend
#endif

int main()
{
    auto hook = &lhal::v2::i2c::LHAL_CHECK_PROVIDER::LHAL_CHECK_HOOK;
    (void)hook;
    return 0;
}
