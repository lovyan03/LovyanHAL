// SPDX-License-Identifier: MIT
#ifndef LHAL_HAL_V2_REMOTE_BUS_CAPABILITIES_WIRE_HPP_
#define LHAL_HAL_V2_REMOTE_BUS_CAPABILITIES_WIRE_HPP_

#include "../bus/capabilities.hpp"
#include "../data.hpp"
#include "../bus/wait.hpp"
#include <optional>

#include <array>
#include <stddef.h>
#include <stdint.h>

namespace lhal::v2::remote::detail {

constexpr uint8_t kBusCapabilitiesWireSchemaVersion = 2;

constexpr bus::BusFeature kKnownBusFeatures[] = {
    bus::BusFeature::ManagedAllocation,
    bus::BusFeature::HardwareBackend,
    bus::BusFeature::LowPowerBackend,
    bus::BusFeature::MasterTransfer,
    bus::BusFeature::Transmit,
    bus::BusFeature::Receive,
    bus::BusFeature::FullDuplex,
    bus::BusFeature::MosiSharedRx,
    bus::BusFeature::SlaveByteTx,
    bus::BusFeature::SlaveByteRx,
    bus::BusFeature::SlaveFrameTx,
    bus::BusFeature::SlaveFrameRx,
    bus::BusFeature::ClockStretch,
    bus::BusFeature::IsrRegMap,
    bus::BusFeature::SlaveRxBackPressure,
    bus::BusFeature::MasterProbe,
    bus::BusFeature::MasterStallLimitConfigurable,
};

// Highest feature ID the wire encoder knows. The table is checked for
// uniqueness and bounds rather than density: a retired ID may leave a hole
// (its value stays reserved on the wire and decodes as skip-and-ignore).
constexpr uint8_t kMaxKnownBusFeatureId = static_cast<uint8_t>(bus::BusFeature::Count) - 1;

// Feature IDs intentionally retired from the table (holes left on the wire).
// Removing a known feature requires listing its reserved ID here.
// 12 = the legacy wire-frame window surface (deleted): an older peer may
// still send it; the decoder accepts and ignores the ID.
constexpr std::array<uint8_t, 2> kRetiredBusFeatureIds{
    static_cast<uint8_t>(bus::BusFeature::RetiredSlaveLegacyWireFrame),
    static_cast<uint8_t>(bus::BusFeature::RetiredMasterWireTimeout)};

constexpr bool busFeaturePartitionIsExact()
{
    constexpr size_t known_count = sizeof(kKnownBusFeatures) / sizeof(kKnownBusFeatures[0]);
    for (size_t i = 0; i < known_count; ++i) {
        if (static_cast<uint8_t>(kKnownBusFeatures[i]) > kMaxKnownBusFeatureId) {
            return false;
        }
        for (size_t j = i + 1; j < known_count; ++j) {
            if (kKnownBusFeatures[i] == kKnownBusFeatures[j]) {
                return false;
            }
        }
    }
    for (size_t i = 0; i < kRetiredBusFeatureIds.size(); ++i) {
        if (kRetiredBusFeatureIds[i] > kMaxKnownBusFeatureId) {
            return false;
        }
        for (size_t j = i + 1; j < kRetiredBusFeatureIds.size(); ++j) {
            if (kRetiredBusFeatureIds[i] == kRetiredBusFeatureIds[j]) {
                return false;
            }
        }
    }
    for (uint16_t id = 0; id <= kMaxKnownBusFeatureId; ++id) {
        bool known = false;
        for (const auto feature : kKnownBusFeatures) {
            known = known || static_cast<uint8_t>(feature) == id;
        }
        bool retired = false;
        for (const auto retired_id : kRetiredBusFeatureIds) {
            retired = retired || retired_id == id;
        }
        if (known == retired) {
            return false;
        }
    }
    return true;
}
static_assert(busFeaturePartitionIsExact(),
              "Known and retired BusFeature IDs must exactly partition the wire ID range");

constexpr bus::BusLimit kKnownBusLimits[] = {
    bus::BusLimit::MaxFrequencyHz,
    bus::BusLimit::MaxAtomicTxBytes,
    bus::BusLimit::MaxAtomicRxBytes,
    bus::BusLimit::MaxSlaveTransactionBytes,
};
static_assert(sizeof(kKnownBusLimits) / sizeof(kKnownBusLimits[0]) + 1 == static_cast<size_t>(bus::BusLimit::Count),
              "Every active BusLimit and the reserved ID 4 must partition the wire IDs");

constexpr size_t kBusCapabilitiesWireHeaderSize = 7;
constexpr size_t kBusCapabilitiesWireMaxKnownRecordSize =
    kBusCapabilitiesWireHeaderSize + sizeof(kKnownBusFeatures) / sizeof(kKnownBusFeatures[0]) +
    5 * sizeof(kKnownBusLimits) / sizeof(kKnownBusLimits[0]) + 1 + 8;
static_assert(kBusCapabilitiesWireMaxKnownRecordSize == 53,
              "Bus capability wire size must be updated when known IDs change");

namespace bus_capabilities_wire {

constexpr bool isKnownFeature(uint8_t id)
{
    for (const auto feature : kKnownBusFeatures) {
        if (static_cast<uint8_t>(feature) == id) {
            return true;
        }
    }
    return false;
}

constexpr bool isKnownLimit(uint8_t id)
{
    for (const auto limit : kKnownBusLimits) {
        if (static_cast<uint8_t>(limit) == id) {
            return true;
        }
    }
    return false;
}

constexpr void putU32LE(uint8_t* dst, uint32_t value)
{
    dst[0] = static_cast<uint8_t>(value & 0xFFu);
    dst[1] = static_cast<uint8_t>((value >> 8) & 0xFFu);
    dst[2] = static_cast<uint8_t>((value >> 16) & 0xFFu);
    dst[3] = static_cast<uint8_t>((value >> 24) & 0xFFu);
}

constexpr uint32_t getU32LE(const uint8_t* src)
{
    return static_cast<uint32_t>(src[0]) | (static_cast<uint32_t>(src[1]) << 8) |
           (static_cast<uint32_t>(src[2]) << 16) | (static_cast<uint32_t>(src[3]) << 24);
}

}  // namespace bus_capabilities_wire

/*! @brief Encode one allocation-free Bus capability record into caller storage. */
inline result_t<size_t> encodeBusCapabilitiesWire(const bus::BusCapabilities& capabilities, data::DataSpan output,
                                                  std::optional<bus::WaitFor> i2c_stall_limit = std::nullopt)
{
    if (i2c_stall_limit && !i2c_stall_limit->representable()) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    uint8_t feature_count = 0;
    for (const auto feature : kKnownBusFeatures) {
        if (capabilities.supports(feature)) {
            ++feature_count;
        }
    }

    uint8_t limit_count = 0;
    for (const auto limit : kKnownBusLimits) {
        if (capabilities.limit(limit).has_value()) {
            ++limit_count;
        }
    }

    const size_t required = kBusCapabilitiesWireHeaderSize + feature_count + static_cast<size_t>(limit_count) * 5 + 1 +
                            (i2c_stall_limit ? 8 : 0);
    if (output.size < required) {
        return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
    }
    if (output.data == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

    size_t offset         = 0;
    output.data[offset++] = kBusCapabilitiesWireSchemaVersion;
    bus_capabilities_wire::putU32LE(output.data + offset, capabilities.generation());
    offset += 4;
    output.data[offset++] = feature_count;
    for (const auto feature : kKnownBusFeatures) {
        if (capabilities.supports(feature)) {
            output.data[offset++] = static_cast<uint8_t>(feature);
        }
    }
    output.data[offset++] = limit_count;
    for (const auto limit : kKnownBusLimits) {
        auto value = capabilities.limit(limit);
        if (!value.has_value()) {
            continue;
        }
        output.data[offset++] = static_cast<uint8_t>(limit);
        bus_capabilities_wire::putU32LE(output.data + offset, value.value());
        offset += 4;
    }
    output.data[offset++] = i2c_stall_limit ? 1 : 0;
    if (i2c_stall_limit) {
        const auto us = i2c_stall_limit->microseconds();
        for (unsigned shift = 0; shift < 64; shift += 8) output.data[offset++] = static_cast<uint8_t>(us >> shift);
    }
    return offset;
}

/*! @brief Decode one exact Bus capability record without allocating. */
inline result_t<bus::BusCapabilities> decodeBusCapabilitiesWire(data::ConstDataSpan record,
                                                                std::optional<bus::WaitFor>* i2c_stall_limit = nullptr)
{
    if (i2c_stall_limit != nullptr) i2c_stall_limit->reset();
    if (record.data == nullptr || record.size < kBusCapabilitiesWireHeaderSize) {
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    const uint8_t schema = record.data[0];
    if (schema != kBusCapabilitiesWireSchemaVersion) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }

    bus::detail::BusCapabilitiesBuilder builder;
    builder.setGeneration(bus_capabilities_wire::getU32LE(record.data + 1));
    size_t offset               = 5;
    const uint8_t feature_count = record.data[offset++];
    if (static_cast<size_t>(feature_count) > record.size - offset) {
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    for (size_t i = 0; i < feature_count; ++i) {
        const uint8_t id = record.data[offset++];
        if (bus_capabilities_wire::isKnownFeature(id)) {
            builder.enable(static_cast<bus::BusFeature>(id));
        }
    }

    if (offset >= record.size) {
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    const uint8_t limit_count = record.data[offset++];
    if (static_cast<size_t>(limit_count) > (record.size - offset) / 5) {
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }

    uint32_t known_limit_mask = 0;
    uint32_t known_limit_values[sizeof(kKnownBusLimits) / sizeof(kKnownBusLimits[0])]{};
    for (size_t i = 0; i < limit_count; ++i) {
        const uint8_t id     = record.data[offset++];
        const uint32_t value = bus_capabilities_wire::getU32LE(record.data + offset);
        offset += 4;
        if (!bus_capabilities_wire::isKnownLimit(id)) {
            continue;
        }
        const uint32_t mask = uint32_t{1} << id;
        if ((known_limit_mask & mask) != 0 && known_limit_values[id] != value) {
            return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
        }
        known_limit_mask |= mask;
        known_limit_values[id] = value;
        builder.setLimit(static_cast<bus::BusLimit>(id), value);
    }
    if (offset >= record.size) return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    const uint8_t present = record.data[offset++];
    if (present > 1 || record.size - offset != (present ? 8u : 0u)) {
        return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
    }
    if (present) {
        uint64_t us = 0;
        for (unsigned shift = 0; shift < 64; shift += 8) us |= uint64_t{record.data[offset++]} << shift;
        if (i2c_stall_limit != nullptr) *i2c_stall_limit = bus::WaitFor::us(us);
    }
    return builder.build();
}

}  // namespace lhal::v2::remote::detail

#endif  // LHAL_HAL_V2_REMOTE_BUS_CAPABILITIES_WIRE_HPP_
