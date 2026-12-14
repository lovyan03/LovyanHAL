// SPDX-License-Identifier: MIT
#ifndef LHAL_BUS_ACQUIRE_LOG_HPP_
#define LHAL_BUS_ACQUIRE_LOG_HPP_

#include "../error.hpp"
#include "../log.hpp"

namespace lhal::v2::bus::detail {

constexpr log::Level acquireLogLevel(error::error_t code)
{
    switch (code) {
        case error::error_t::INVALID_ARGUMENT:
        case error::error_t::INVALID_STATE:
        case error::error_t::NOT_IMPLEMENTED:
        case error::error_t::UNSUPPORTED:
            return log::Level::Warn;
        case error::error_t::UNKNOWN_ERROR:
        case error::error_t::I2C_BUS_ERROR:
        case error::error_t::IO_ERROR:
        case error::error_t::OUT_OF_RESOURCE:
        case error::error_t::REMOTE_FAULT:
        case error::error_t::PROTOCOL_ERROR:
        case error::error_t::CHECKSUM_ERROR:
        case error::error_t::DISCONNECTED:
            return log::Level::Error;
        default:
            return log::Level::None;
    }
}

}  // namespace lhal::v2::bus::detail

#endif
