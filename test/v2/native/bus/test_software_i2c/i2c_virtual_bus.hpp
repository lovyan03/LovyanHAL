// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_V2_NATIVE_BUS_TEST_SOFTWARE_I2C_I2C_VIRTUAL_BUS_HPP
#define LHAL_TEST_V2_NATIVE_BUS_TEST_SOFTWARE_I2C_I2C_VIRTUAL_BUS_HPP

// Test-local compat layer over lhal::v2::i2c::virtual_bus.hpp (the
// in-process virtual I2C wire harness, now part of the M5HAL sources).
// Keeps the `service_proto::` names this test suite was written against,
// plus two pieces the shared header intentionally does not carry:
//   - debug helpers (`SlaveEndpoint::received()` / `masterAcks()`) that
//     drain a transaction / dump the ack history for assertions
//   - `SlaveTransactionResponder` / `SlaveStreamReplyResponder`, tick-driven
//     test responders with no production use

#include <LovyanHAL.hpp>
#include <lhal/hal/v2/i2c/virtual_bus.hpp>

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace service_proto {

using IService      = lhal::v2::service::IService;
using ServiceResult = lhal::v2::service::ServiceResult;
using ServiceRunner = lhal::v2::service::ServiceRunner;

using VirtualOpenDrainBus             = lhal::v2::i2c::VirtualOpenDrainBus;
using VirtualOpenDrainSlaveLineDriver = lhal::v2::i2c::VirtualOpenDrainSlaveLineDriver;
using VirtualI2CPort                  = lhal::v2::i2c::VirtualI2CPort;
using VirtualI2CGPIO                  = lhal::v2::i2c::VirtualI2CGPIO;

// Wraps lhal::v2::i2c::ScopedVirtualI2CGPIO bound to the Lovyan_Hal singleton
// group, so existing call sites (`ScopedVirtualI2CGPIO gpio{scl_port,
// sda_port};`) keep working. This test suite's master side goes through
// `Bus_software`, which resolves `gpio_number_t` against the singleton
// `Lovyan_Hal.Gpio` (not an arbitrary GPIOGroup instance) -- registering
// elsewhere would leave the master unable to find the virtual SCL/SDA pins.
class ScopedVirtualI2CGPIO {
public:
    ScopedVirtualI2CGPIO(VirtualI2CPort& scl, VirtualI2CPort& sda) : _scoped(scl, sda, lhal::v2::Lovyan_Hal.Gpio)
    {
    }

    lhal::v2::types::gpio_number_t scl() const
    {
        return _scoped.scl();
    }
    lhal::v2::types::gpio_number_t sda() const
    {
        return _scoped.sda();
    }

private:
    lhal::v2::i2c::ScopedVirtualI2CGPIO _scoped;
};

// Adds the debug-only draining helpers this test suite asserts on back onto
// SlaveEndpoint; production code has no use for peeking at raw received
// bytes / the ack history, so they live here rather than in virtual_bus.hpp.
class SlaveEndpoint : public lhal::v2::i2c::SlaveEndpoint {
public:
    using Base = lhal::v2::i2c::SlaveEndpoint;
    using Base::Base;

    // Drain whatever the queued accessor's RX byte queue currently holds.
    const std::vector<uint8_t>& received()
    {
        _received.clear();
        uint8_t buffer[64] = {};
        auto read          = accessor().read(lhal::v2::data::DataSpan{buffer, sizeof(buffer)});
        if (read.has_value()) {
            _received.assign(buffer, buffer + read.value());
        }
        return _received;
    }
    const std::vector<bool>& masterAcks()
    {
        _master_acks.clear();
        for (size_t i = 0; i < bus().masterAckCount(); ++i) {
            _master_acks.push_back(bus().masterAckAt(i));
        }
        return _master_acks;
    }

private:
    std::vector<uint8_t> _received;
    std::vector<bool> _master_acks;
};

// Tick-driven test responder over the queued byte lifecycle: drains RX into
// `received()`, and once `min_rx_bytes_before_write` bytes have arrived queues
// `tx_bytes` as the reply (under tx_underrun=Stretch the wire engine holds the
// master while the TX queue is empty, so a reply queued mid-transaction still
// makes the read -- same timing contract the old window responder relied on).
// A transaction boundary is observed through the bus's STOP counter, gated on
// this responder having drained RX or queued a reply first. CONTRACT: a
// zero-byte transaction (address ACK + immediate STOP, e.g. a probe) carries
// no such activity and is indistinguishable from the master-init line
// glitches this gate exists to absorb -- it is NOT observed as a boundary.
// Drive at least one data byte per transaction through this responder.
class SlaveTransactionResponder : public lhal::v2::service::IService {
public:
    SlaveTransactionResponder(SlaveEndpoint& endpoint, const std::vector<uint8_t>& tx_bytes,
                              size_t min_rx_bytes_before_write = 0, bool repeat = false)
        : _endpoint(endpoint),
          _tx_bytes(tx_bytes),
          _min_rx_bytes_before_write(min_rx_bytes_before_write),
          _repeat(repeat)
    {
    }

    const std::vector<uint8_t>& received() const
    {
        return _received;
    }
    bool ended() const
    {
        return _ended;
    }

    lhal::v2::service::ServicePoll serviceImpl(const lhal::v2::service::ServiceContext&) override
    {
        if (_ended && !_repeat) {
            return lhal::v2::service::ServiceResult::Idle;
        }
        if (!_baselined) {
            _stop_baseline = _endpoint.stopCount();
            _baselined     = true;
        }

        uint8_t buffer[64] = {};
        auto read          = _endpoint.accessor().read(lhal::v2::data::DataSpan{buffer, sizeof(buffer)});
        if (read.has_value() && read.value() != 0) {
            _received.insert(_received.end(), buffer, buffer + read.value());
            _activity = true;
        }

        if (!_wrote && !_tx_bytes.empty() && _received.size() >= _min_rx_bytes_before_write) {
            auto write =
                _endpoint.accessor().write(lhal::v2::data::ConstDataSpan{_tx_bytes.data(), _tx_bytes.size()});
            if (write.has_value() && write.value() == _tx_bytes.size()) {
                _wrote    = true;
                _activity = true;
            }
        }

        if (_endpoint.stopCount() != _stop_baseline) {
            _stop_baseline = _endpoint.stopCount();
            // Only a STOP that closes a transaction this responder took part
            // in ends it -- line glitches during master-side init also count
            // a STOP on the engine, and must not consume the responder.
            if (_activity) {
                _ended    = true;
                _activity = false;
                if (_repeat) {
                    _wrote = false;
                    return lhal::v2::service::ServiceResult::Progress;
                }
                return lhal::v2::service::ServiceResult::Done;
            }
        }
        return lhal::v2::service::ServiceResult::Progress;
    }

private:
    SlaveEndpoint& _endpoint;
    std::vector<uint8_t> _tx_bytes;
    std::vector<uint8_t> _received;
    size_t _min_rx_bytes_before_write = 0;
    bool _repeat                      = false;
    bool _baselined                   = false;
    size_t _stop_baseline             = 0;
    bool _wrote                       = false;
    bool _activity                    = false;
    bool _ended                       = false;
};

// Streams a fixed reply to the master over the queued TX byte queue: writes
// as much as the queue accepts each tick and advances past what was accepted,
// until the whole reply is queued. With tx_underrun=Stretch the wire engine
// holds the master whenever the queue momentarily empties, so a reply far
// larger than the queue storage streams out intact. Exercises the queued TX
// drain/refill contract. No transaction-boundary observation: once the whole
// reply is queued the responder is done -- the engine transmits the queued
// tail on its own.
class SlaveStreamReplyResponder : public lhal::v2::service::IService {
public:
    SlaveStreamReplyResponder(SlaveEndpoint& endpoint, std::vector<uint8_t> reply)
        : _endpoint(endpoint), _reply(std::move(reply))
    {
    }

    size_t written() const
    {
        return _off;
    }
    bool ended() const
    {
        return _off >= _reply.size();
    }

    lhal::v2::service::ServicePoll serviceImpl(const lhal::v2::service::ServiceContext&) override
    {
        if (_off >= _reply.size()) {
            return lhal::v2::service::ServiceResult::Done;
        }
        auto wrote =
            _endpoint.accessor().write(lhal::v2::data::ConstDataSpan{_reply.data() + _off, _reply.size() - _off});
        if (wrote.has_value() && wrote.value() != 0) {
            _off += wrote.value();
        }
        return lhal::v2::service::ServiceResult::Progress;
    }

private:
    SlaveEndpoint& _endpoint;
    std::vector<uint8_t> _reply;
    size_t _off = 0;
};

}  // namespace service_proto

#endif
