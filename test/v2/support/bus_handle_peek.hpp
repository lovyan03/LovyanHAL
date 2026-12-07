// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_V2_SUPPORT_BUS_HANDLE_PEEK_HPP
#define LHAL_TEST_V2_SUPPORT_BUS_HANDLE_PEEK_HPP

// Test helpers for buses that the process-wide bus registry owns.
//
// `BusView::acquire()` returns a handle, not the bus. Tests that observe
// backend state (backend kind, controller id, capabilities, ...) look the bus
// up through the registry's lifetime gate with `peekBus(handle)`. The pointer
// is valid until the bus is closed; tests must not keep it across a close.
//
// The registry outlives every test and keeps a bus open until it is closed,
// so a test that does not close what it acquired would leave slots (and
// owner domain ids) occupied for the following tests. `installBusRegistryCleanup()`
// closes every domain after each test. A slot that is still occupied after
// that (an Access left open, a bus whose close keeps failing) fails the test:
// a test that leaves such a bus on purpose must settle it before it returns.
//
// Usage (after InitGoogleTest, before RUN_ALL_TESTS):
//     m5hal_test_support::installBusRegistryCleanup();

#include <LovyanHAL.hpp>
#include <gtest/gtest.h>

#include <cstdio>

namespace m5hal_test_support {

template <::lhal::v2::types::bus_kind_t Kind>
struct KindBusOf;
template <>
struct KindBusOf<::lhal::v2::types::bus_kind_t::I2C> {
    using type = ::lhal::v2::i2c::IBus;
};
template <>
struct KindBusOf<::lhal::v2::types::bus_kind_t::SPI> {
    using type = ::lhal::v2::spi::IBus;
};
template <>
struct KindBusOf<::lhal::v2::types::bus_kind_t::UART> {
    using type = ::lhal::v2::uart::IBus;
};
template <>
struct KindBusOf<::lhal::v2::types::bus_kind_t::I2S> {
    using type = ::lhal::v2::i2s::IBus;
};
template <>
struct KindBusOf<::lhal::v2::types::bus_kind_t::PDM> {
    using type = ::lhal::v2::pdm::IBus;
};

// The bus a handle names, or nullptr when it is closed. Test-only: library
// code never exposes the bus outside an Access.
template <class Handle>
typename KindBusOf<Handle::kKind>::type* peekBus(const Handle& handle)
{
    using Bus      = typename KindBusOf<Handle::kKind>::type;
    auto& registry = ::lhal::v2::bus::GlobalBusRegistry::instance();
    auto entered   = registry.enterAccess(handle.token(), Handle::kKind, Handle::kRole);
    if (!entered.has_value()) {
        return nullptr;
    }
    (void)registry.leaveAccess(handle.token());
    return static_cast<Bus*>(entered.value());
}

// Closes the buses of one owner domain. A test fixture that owns a backend
// calls this from its destructor when the buses reference state that dies
// with the fixture (fake backends logging into the fixture, ...): the
// per-test cleanup below runs only after the test's locals are gone.
inline void closeDomainBuses(uint8_t domain)
{
    if (domain != 0) {
        (void)::lhal::v2::bus::GlobalBusRegistry::instance().closeDomain(domain);
    }
}

// Closes every bus of every owner domain. Returns the number of slots left.
inline size_t closeAllRegistryBuses(void)
{
    auto& registry = ::lhal::v2::bus::GlobalBusRegistry::instance();
    for (unsigned domain = 0; domain < 256u; ++domain) {
        if (registry.occupiedCount(static_cast<uint8_t>(domain)) != 0) {
            (void)registry.closeDomain(static_cast<uint8_t>(domain));
        }
    }
    return registry.occupiedCount();
}

class BusRegistryCleanup : public ::testing::EmptyTestEventListener {
public:
    void OnTestEnd(const ::testing::TestInfo& info) override
    {
        const size_t left = closeAllRegistryBuses();
        if (left != 0) {
            std::fprintf(stderr, "[bus-registry] %s.%s left %u registry slot(s) occupied\n", info.test_suite_name(),
                         info.name(), static_cast<unsigned>(left));
            ADD_FAILURE() << info.test_suite_name() << "." << info.name() << " left " << left
                          << " registry slot(s) occupied after cleanup";
        }
    }
};

inline void installBusRegistryCleanup(void)
{
    ::testing::UnitTest::GetInstance()->listeners().Append(new BusRegistryCleanup());
}

}  // namespace m5hal_test_support

#endif  // LHAL_TEST_V2_SUPPORT_BUS_HANDLE_PEEK_HPP
