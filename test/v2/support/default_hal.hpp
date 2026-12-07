// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_V2_SUPPORT_DEFAULT_HAL_HPP
#define LHAL_TEST_V2_SUPPORT_DEFAULT_HAL_HPP

// The default Hal (`Lovyan_Hal`) is not bound by construction. A test that
// builds a bus directly, or reaches the local pins through `Lovyan_Hal`, binds it
// to the local device once, before any test runs:
//
//     int main(int argc, char** argv) {
//         ::testing::InitGoogleTest(&argc, argv);
//         m5hal_test_support::beginDefaultHal();
//         return RUN_ALL_TESTS();
//     }

#include <LovyanHAL.hpp>

#include <cstdio>
#include <cstdlib>

namespace m5hal_test_support {

inline void beginDefaultHal(void)
{
    const auto begun = lhal::v2::getLovyan_Hal().begin();
    if (!begun.has_value()) {
        std::fprintf(stderr, "[default-hal] Lovyan_Hal.begin() failed: %s\n", lhal::v2::error::toString(begun.error()));
        std::abort();
    }
}

// A test that drives a backend of its own `ResourceDomain` (instead of
// acquiring through a Hal) keeps one of these next to the domain: the
// domain is bound to the local device for as long as it lives, which is what
// a bus that resolves pins on the domain's resources asks for.
class LocallyBoundDomain {
public:
    explicit LocallyBoundDomain(const lhal::v2::ResourceDomain& domain) : _hal{domain}
    {
        const auto begun = _hal.begin();
        if (!begun.has_value()) {
            std::fprintf(stderr, "[bound-domain] Hal::begin() failed: %s\n", lhal::v2::error::toString(begun.error()));
            std::abort();
        }
    }

private:
    lhal::v2::Hal _hal;
};

}  // namespace m5hal_test_support

#endif  // LHAL_TEST_V2_SUPPORT_DEFAULT_HAL_HPP
