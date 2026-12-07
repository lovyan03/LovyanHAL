// SPDX-License-Identifier: MIT
#ifndef TEST_V2_NATIVE_BUS_STATIC_BUS_VIEW_CONTRACT_HPP_
#define TEST_V2_NATIVE_BUS_STATIC_BUS_VIEW_CONTRACT_HPP_

#include <LovyanHAL.hpp>
#include <gtest/gtest.h>
#include "support/bus_handle_peek.hpp"

namespace lhal::v2::test::bus_contract {

template <class View>
void expectStaticCommitSurface(View& view)
{
    EXPECT_TRUE(view.commitBuses(lhal::v2::bus::WaitForever{}).has_value());
    EXPECT_EQ(view.hardwareInUse(), 0u);
}

template <class Traits, class View, class LogicalConfig>
void expectStaticLogicalAcquireContract(View& view, LogicalConfig valid_req, LogicalConfig unset_pin_req)
{
    auto portable = view.acquire(Traits::portableConfig(valid_req));
    ASSERT_TRUE(portable.has_value()) << error::toString(portable.error());
    auto logical = view.acquire(valid_req);
    ASSERT_TRUE(logical.has_value()) << error::toString(logical.error());
    EXPECT_EQ(logical.value(), portable.value());

    LogicalConfig hardware  = valid_req;
    hardware.intent.require = types::backend_caps::HARDWARE;
    auto required           = view.acquire(hardware);
    ASSERT_TRUE(required.has_value()) << error::toString(required.error());
    EXPECT_EQ(required.value(), portable.value());

    auto unset_pins = view.acquire(Traits::portableConfig(unset_pin_req));
    auto unset_pin  = view.acquire(unset_pin_req);
    ASSERT_EQ(unset_pin.has_value(), unset_pins.has_value());
    if (unset_pins.has_value()) {
        EXPECT_EQ(unset_pin.value(), unset_pins.value());
    } else {
        EXPECT_EQ(unset_pin.error(), unset_pins.error());
    }

    LogicalConfig software = valid_req;
    software.intent.forbid = types::backend_caps::HARDWARE;
    auto conflicting       = view.acquire(software);
    ASSERT_FALSE(conflicting.has_value());
    EXPECT_EQ(conflicting.error(), error::error_t::UNSUPPORTED);

    LogicalConfig invalid_intent  = valid_req;
    invalid_intent.intent.require = types::backend_caps::HARDWARE;
    invalid_intent.intent.forbid  = types::backend_caps::HARDWARE;
    auto invalid_intent_result    = view.acquire(invalid_intent);
    ASSERT_FALSE(invalid_intent_result.has_value());
    EXPECT_EQ(invalid_intent_result.error(), error::error_t::INVALID_ARGUMENT);
}

}  // namespace lhal::v2::test::bus_contract

#endif  // TEST_V2_NATIVE_BUS_STATIC_BUS_VIEW_CONTRACT_HPP_
