// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_SUPPORT_NO_LOCAL_DOMAIN_BACKEND_HPP
#define LHAL_TEST_SUPPORT_NO_LOCAL_DOMAIN_BACKEND_HPP

#include <LovyanHAL.hpp>

namespace lhal_test_support {

// A backend with no local resource domain, which is how a remote backend
// looks to a native provider. Native policies must be refused on it with
// UNSUPPORTED before the backend is asked for anything: `calls` counts every
// request that reached it. Its owner domain id is 0, so a provider that
// skipped the check would fail differently (OUT_OF_RESOURCE).
struct NoLocalDomainBackend : lhal::v2::bus::IHalBackend {
    unsigned calls = 0;

    uint8_t ownerDomainId(void) const override
    {
        return 0;
    }
    lhal::v2::result_t<lhal::v2::bus::BusHandleToken> acquireBusPortable(lhal::v2::types::bus_kind_t,
                                                                         const lhal::v2::bus::ResourceKey&,
                                                                         const lhal::v2::bus::IBusConfig&) override
    {
        ++calls;
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::NOT_IMPLEMENTED);
    }
    lhal::v2::result_t<lhal::v2::bus::BusHandleToken> acquireBusLogical(
        lhal::v2::types::bus_kind_t, const lhal::v2::bus::ResourceKey&,
        const lhal::v2::bus::AllocationRequest&) override
    {
        ++calls;
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::NOT_IMPLEMENTED);
    }
    lhal::v2::result_t<void> commitBuses(lhal::v2::types::bus_kind_t, lhal::v2::bus::Wait) override
    {
        ++calls;
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::NOT_IMPLEMENTED);
    }
};

}  // namespace lhal_test_support

#endif
