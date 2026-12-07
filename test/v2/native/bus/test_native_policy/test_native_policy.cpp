// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>
#include "support/bus_handle_peek.hpp"
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"
#include "support/no_local_domain_backend.hpp"
#include <LovyanHAL.hpp>

#include <string>
#include <tuple>
#include <type_traits>

namespace {

namespace native = lhal::v2::native;

TEST(NativePolicy, BorrowedIsPointerSizedAndPreservesExactResource)
{
    int resource = 42;
    auto policy  = native::borrowed(resource);

    static_assert(sizeof(policy) == sizeof(void*), "borrowed policy must remain pointer-sized");
    static_assert(native::is_borrowed<decltype(policy)>::value, "borrowed policy trait mismatch");
    static_assert(!native::is_managed<decltype(policy)>::value, "borrowed policy classified as managed");
    EXPECT_EQ(&policy.resource(), &resource);
}

TEST(NativePolicy, ManagedOwnsDecayedArguments)
{
    std::string path = "/dev/example";
    auto policy      = native::managed(path, 7);

    static_assert(native::is_managed<decltype(policy)>::value, "managed policy trait mismatch");
    static_assert(!native::is_borrowed<decltype(policy)>::value, "managed policy classified as borrowed");
    path.clear();
    EXPECT_EQ(std::get<0>(policy.arguments()), "/dev/example");
    EXPECT_EQ(std::get<1>(policy.arguments()), 7);
}

// A native policy is dispatched by the type of the native resource. A type
// that no enabled framework accepts is unsupported on every kind, whichever
// provider serves the portable acquire.
TEST(NativePolicy, AcquireUsesTheSameNameAndRejectsANativeTypeNoFrameworkAccepts)
{
    namespace v2 = lhal::v2;
    auto& hal    = v2::getLovyan_Hal();
    v2::i2c::BusConfig i2c_config;
    i2c_config.pin_scl = 22;
    i2c_config.pin_sda = 21;
    int not_a_bus      = 0;

    auto managed = hal.I2C.acquire(i2c_config, native::managed(7));
    ASSERT_FALSE(managed.has_value());
    EXPECT_EQ(managed.error(), v2::error::error_t::UNSUPPORTED);
    auto borrowed = hal.I2C.acquire(i2c_config, native::borrowed(not_a_bus));
    ASSERT_FALSE(borrowed.has_value());
    EXPECT_EQ(borrowed.error(), v2::error::error_t::UNSUPPORTED);

    EXPECT_EQ(hal.SPI.acquire(v2::spi::BusConfig{}, native::borrowed(not_a_bus)).error(),
              v2::error::error_t::UNSUPPORTED);
    EXPECT_EQ(hal.UART.acquire(v2::uart::BusConfig{}, native::borrowed(not_a_bus)).error(),
              v2::error::error_t::UNSUPPORTED);
    EXPECT_EQ(hal.I2S.acquire(v2::i2s::BusConfig{}, native::managed(7)).error(), v2::error::error_t::UNSUPPORTED);
    EXPECT_EQ(hal.PDM.acquire(v2::pdm::BusConfig{}, native::managed(7)).error(), v2::error::error_t::UNSUPPORTED);
}

#if LHAL_FRAMEWORK_HAS_POSIX && LHAL_CONFIG_POSIX_UART
// A backend without a local domain (a remote one) cannot open or adopt a
// device of this host: the POSIX policies are refused before the backend is
// asked for anything and before the device is touched.
TEST(NativePolicy, PosixUartPoliciesAreUnsupportedOnABackendWithoutALocalDomain)
{
    namespace v2   = lhal::v2;
    namespace uart = lhal::v2::uart;
    m5hal_test_support::NoLocalDomainBackend remote_like;
    const uart::BusConfig config;

    auto by_path = uart::NativeProvider<native::Managed<uart::NativePath>>::acquire(
        remote_like, config, native::managed(uart::NativePath{"/dev/null"}));
    ASSERT_FALSE(by_path.has_value());
    EXPECT_EQ(by_path.error(), v2::error::error_t::UNSUPPORTED);

    auto by_path_with_options = uart::NativeProvider<native::Managed<uart::NativePath, uart::NativeOptions>>::acquire(
        remote_like, config, native::managed(uart::NativePath{"/dev/null"}, uart::NativeOptions{}));
    ASSERT_FALSE(by_path_with_options.has_value());
    EXPECT_EQ(by_path_with_options.error(), v2::error::error_t::UNSUPPORTED);

    uart::NativeFd not_open{-1};
    auto by_fd = uart::NativeProvider<native::Borrowed<uart::NativeFd>>::acquire(remote_like, config,
                                                                                 native::borrowed(not_open));
    ASSERT_FALSE(by_fd.has_value());
    EXPECT_EQ(by_fd.error(), v2::error::error_t::UNSUPPORTED);
    EXPECT_EQ(remote_like.calls, 0u);
}
#endif

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    m5hal_test_support::installGtestWatchdog();
    m5hal_test_support::installBusRegistryCleanup();
    m5hal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
