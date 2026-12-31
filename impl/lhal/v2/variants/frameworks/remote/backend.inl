// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_BACKEND_INL_
#define LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_BACKEND_INL_

#include "lhal/v2/variants/frameworks/remote/backend.hpp"
#include "lhal/v2/variants/frameworks/remote/detail_helpers.hpp"

#include "lhal/v2/hal/bytecode/bytecode.hpp"

namespace lhal::v2::remote {

result_t<void> RemoteBackend::ensureNegotiated()
{
    if (_negotiated.load(std::memory_order_acquire)) return {};
    if (!_session) return lhal::v2::make_unexpected(error::error_t::CLOSED);
    RemoteSessionHandle::Lease lease{*_session};
    if (!lease) return lhal::v2::make_unexpected(lease.error());
    // Re-check under the lease: a thread that waited here while another
    // negotiated must not hello() again -- the second Hello resets the
    // server and destroys dynamic buses the first thread just created.
    if (_negotiated.load(std::memory_order_acquire)) return {};
    auto hello = lease.session().hello();
    if (!hello.has_value()) return hello;
    auto decoded = detail::decodeHelloCaps(lease.session().lastResponse());
    if (!decoded.has_value()) return lhal::v2::make_unexpected(decoded.error());
    _caps = *decoded;
    _negotiated.store(true, std::memory_order_release);
    return {};
}

result_t<bus::ResourceKey> RemoteBackend::sessionResourceKey(types::bus_kind_t kind,
                                                             const bus::ResourceKey& target) const
{
    if (!_session || _session->generation() == 0 || !target.isValid() || target.kind != kind ||
        target.tag != bus::ResourceTag::Pins) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return bus::ResourceKey::makeRemote(kind, _session->generation(), target.payload.pins.values, target.value_count,
                                        static_cast<uint16_t>(bus::ResourceTag::Pins));
}

result_t<bus::BusHandleToken> RemoteBackend::acquireBusPortable(types::bus_kind_t kind, const bus::ResourceKey& id,
                                                                const bus::IBusConfig& cfg)
{
    bool created = false;
    return acquireBusPortableTracked(kind, id, cfg, created);
}

result_t<bus::BusHandleToken> RemoteBackend::acquireBusPortableTracked(types::bus_kind_t kind,
                                                                       const bus::ResourceKey& id,
                                                                       const bus::IBusConfig& cfg, bool& created)
{
    created = false;
    if (!id.isValid() || id.kind != kind || cfg.getBusKind() != kind) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    uint8_t pin_buf[16];
    auto pin_r = extractPinConfig(kind, cfg, pin_buf, sizeof(pin_buf));
    if (!pin_r.has_value()) {
        return lhal::v2::make_unexpected(pin_r.error());
    }
    if (_domain_id == 0) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    if (!_session) {
        return lhal::v2::make_unexpected(error::error_t::CLOSED);
    }
    auto session_key = sessionResourceKey(kind, id);
    if (!session_key.has_value()) {
        return lhal::v2::make_unexpected(session_key.error());
    }
    auto negotiated = ensureNegotiated();
    if (!negotiated.has_value()) return lhal::v2::make_unexpected(negotiated.error());
    data::ConstDataSpan pin_config{pin_buf, pin_r.value()};
    bus::NativeClaim none;
    return bus::GlobalBusRegistry::instance().acquireOrFind(
        _domain_id, kind, bus::BusRole::Master, session_key.value(), bus::BindingDescriptor{}, none,
        [&](bus::IBus& existing) -> result_t<void> {
            if (!sameBaseConfig(kind, existing.getConfig(), cfg)) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
            }
            return {};
        },
        [&]() -> result_t<std::unique_ptr<bus::IBus>> { return createRemoteBus(kind, pin_config, cfg); }, &created);
}

result_t<bus::ResourceKey> RemoteBackend::portableRegistryKey(types::bus_kind_t kind, const bus::ResourceKey& id) const
{
    return sessionResourceKey(kind, id);
}

bool RemoteBackend::portableConfigCompatible(types::bus_kind_t kind, const bus::IBusConfig& current,
                                             const bus::IBusConfig& requested) const
{
    return sameBaseConfig(kind, current, requested);
}

result_t<bus::BusHandleToken> RemoteBackend::acquireBusLogical(types::bus_kind_t kind, const bus::ResourceKey& id,
                                                               const bus::AllocationRequest& req)
{
    if (!id.isValid() || id.kind != kind || req.kind != kind || !(req.identity == id) || req.config == nullptr ||
        !req.intent.valid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (kind == types::bus_kind_t::I2C) {
        i2c::IBusConfig cfg;
        i2c::BusTraits::applyAdopt(cfg, *static_cast<const i2c::LogicalBusConfig*>(req.config));
        return acquireBusPortable(kind, id, cfg);
    }
    // AllocationIntent is local resolver metadata and is not carried by the
    // BusCreate wire format. Do not silently drop an SPI protocol guarantee:
    // remote feature negotiation must be added before a peer can promise it.
    if (kind == types::bus_kind_t::SPI && (req.intent.require & spi::caps::MOSI_SHARED_RX) != 0) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    uint8_t pin_buf[16];
    auto pin_r = extractPinConfigFromLogical(kind, req.config, pin_buf, sizeof(pin_buf));
    if (!pin_r.has_value()) {
        return lhal::v2::make_unexpected(pin_r.error());
    }
    auto negotiated = ensureNegotiated();
    if (!negotiated.has_value()) return lhal::v2::make_unexpected(negotiated.error());
    auto session_key = sessionResourceKey(kind, id);
    if (!session_key.has_value()) {
        return lhal::v2::make_unexpected(session_key.error());
    }
    if (_domain_id == 0) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    data::ConstDataSpan pin_config{pin_buf, pin_r.value()};
    return bus::GlobalBusRegistry::instance().acquireOrFind(
        _domain_id, kind, bus::BusRole::Master, session_key.value(),
        [&]() -> result_t<std::unique_ptr<bus::IBus>> { return createRemoteBusFromLogical(kind, pin_config); });
}

result_t<void> RemoteBackend::commitBuses(types::bus_kind_t kind, bus::Wait wait)
{
    (void)kind;
    auto converted = bus::detail::checkedWaitMilliseconds(wait);
    if (!converted.has_value()) return lhal::v2::make_unexpected(converted.error());
    return {};
}

bool RemoteBackend::sameBaseConfig(types::bus_kind_t kind, const bus::IBusConfig& current,
                                   const bus::IBusConfig& requested)
{
    switch (kind) {
        case types::bus_kind_t::I2C: {
            const auto& a = static_cast<const i2c::IBusConfig&>(current);
            const auto& b = static_cast<const i2c::IBusConfig&>(requested);
            return i2c::BusTraits::configCompatible(a, b);
        }
        case types::bus_kind_t::SPI: {
            const auto& a = static_cast<const spi::IBusConfig&>(current);
            const auto& b = static_cast<const spi::IBusConfig&>(requested);
            return a.pin_clk == b.pin_clk && a.pin_mosi == b.pin_mosi && a.pin_miso == b.pin_miso;
        }
        case types::bus_kind_t::UART: {
            const auto& a              = static_cast<const uart::IBusConfig&>(current);
            const auto& b              = static_cast<const uart::IBusConfig&>(requested);
            constexpr auto kBufferUnit = bus::WireCodec<uart::IBusConfig>::kBufferUnit;
            return a.pin_tx == b.pin_tx && a.pin_rx == b.pin_rx &&
                   bus::wire::bufferUnits<kBufferUnit>(a.rx_buffer_size) ==
                       bus::wire::bufferUnits<kBufferUnit>(b.rx_buffer_size) &&
                   bus::wire::bufferUnits<kBufferUnit>(a.tx_buffer_size) ==
                       bus::wire::bufferUnits<kBufferUnit>(b.tx_buffer_size);
        }
        case types::bus_kind_t::I2S: {
            const auto& a              = static_cast<const i2s::IBusConfig&>(current);
            const auto& b              = static_cast<const i2s::IBusConfig&>(requested);
            constexpr auto kBufferUnit = bus::WireCodec<i2s::IBusConfig>::kBufferUnit;
            return a.pin_bclk == b.pin_bclk && a.pin_ws == b.pin_ws && a.pin_dout == b.pin_dout &&
                   a.pin_din == b.pin_din && a.role == b.role &&
                   bus::wire::bufferUnits<kBufferUnit>(a.tx_buffer_size) ==
                       bus::wire::bufferUnits<kBufferUnit>(b.tx_buffer_size) &&
                   bus::wire::bufferUnits<kBufferUnit>(a.rx_buffer_size) ==
                       bus::wire::bufferUnits<kBufferUnit>(b.rx_buffer_size);
        }
        case types::bus_kind_t::PDM: {
            const auto& a              = static_cast<const pdm::IBusConfig&>(current);
            const auto& b              = static_cast<const pdm::IBusConfig&>(requested);
            constexpr auto kBufferUnit = bus::WireCodec<pdm::IBusConfig>::kBufferUnit;
            return a.pin_clk == b.pin_clk && a.pin_din == b.pin_din &&
                   bus::wire::bufferUnits<kBufferUnit>(a.rx_buffer_size) ==
                       bus::wire::bufferUnits<kBufferUnit>(b.rx_buffer_size);
        }
        default:
            return false;
    }
}

result_t<std::unique_ptr<bus::IBus>> RemoteBackend::createRemoteBus(types::bus_kind_t kind,
                                                                    data::ConstDataSpan pin_config,
                                                                    const bus::IBusConfig& cfg)
{
    const uint8_t bus_id = allocateBusId(kind);
    if (bus_id == 0xFF) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    auto bus_lease = std::make_shared<RemoteBusLease>(_session, _bus_ids, kind, bus_id);
    if (!bus_lease) {
        freeBusId(kind, bus_id);
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    auto proxy = makeProxyBus(kind, bus_id, cfg, bus_lease);
    if (!proxy.has_value()) {
        return lhal::v2::make_unexpected(proxy.error());
    }
    bus_lease->arm();
    auto capabilities = sendCreateBus(kind, bus_id, pin_config);
    if (!capabilities.has_value()) {
        return lhal::v2::make_unexpected(capabilities.error());
    }
    setProxyCapabilities(kind, *proxy.value(), capabilities.value());
    return proxy;
}

result_t<std::unique_ptr<bus::IBus>> RemoteBackend::createRemoteBusFromLogical(types::bus_kind_t kind,
                                                                               data::ConstDataSpan pin_config)
{
    const uint8_t bus_id = allocateBusId(kind);
    if (bus_id == 0xFF) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    auto bus_lease = std::make_shared<RemoteBusLease>(_session, _bus_ids, kind, bus_id);
    if (!bus_lease) {
        freeBusId(kind, bus_id);
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    auto proxy = makeProxyBusFromPinConfig(kind, bus_id, pin_config, bus_lease);
    if (!proxy.has_value()) {
        return lhal::v2::make_unexpected(proxy.error());
    }
    bus_lease->arm();
    auto capabilities = sendCreateBus(kind, bus_id, pin_config);
    if (!capabilities.has_value()) {
        return lhal::v2::make_unexpected(capabilities.error());
    }
    setProxyCapabilities(kind, *proxy.value(), capabilities.value());
    return proxy;
}

result_t<Capabilities::BusEntry> RemoteBackend::sendCreateBus(types::bus_kind_t kind, uint8_t bus_id,
                                                              data::ConstDataSpan pin_config)
{
    uint8_t script_buf[kMaxScriptSize];
    data::MemorySink script{script_buf, sizeof(script_buf)};
    bytecode::BytecodeEncoder enc{script};
    auto r = enc.busCreate(kind, bus_id, kDefaultStoreId, pin_config);
    if (r.has_value()) {
        r = enc.end();
    }
    if (!r.has_value()) {
        return lhal::v2::make_unexpected(r.error());
    }
    if (!_session) {
        return lhal::v2::make_unexpected(error::error_t::CLOSED);
    }
    RemoteSessionHandle::Lease lease{*_session};
    if (!lease) {
        return lhal::v2::make_unexpected(lease.error());
    }
    auto& session = lease.session();
    auto req      = session.request({script_buf, script.written()});
    if (!req.has_value()) {
        return lhal::v2::make_unexpected(req.error());
    }
    ResponseDecoder response;
    auto decoded = detail::decodeResponseStatus(session.lastResponse(), &response);
    if (!decoded.has_value()) {
        return lhal::v2::make_unexpected(decoded.error());
    }

    bus::BusCapabilities capabilities;
    std::optional<bus::WaitFor> stall;
    const auto stored = response.storedData(kDefaultStoreId);
    if (stored.size != 0) {
        auto wire = detail::decodeBusCapabilitiesWire(stored, &stall);
        if (wire.has_value()) {
            capabilities = wire.value();
        } else if (wire.error() != error::error_t::UNSUPPORTED) {
            return lhal::v2::make_unexpected(wire.error());
        }
    }

    // The server's backend generation is meaningful only inside that peer.
    // Bind the public remote snapshot to this client session generation.
    uint64_t session_generation = _session ? _session->generation() : 0;
    uint32_t bound_generation =
        static_cast<uint32_t>(session_generation) ^ static_cast<uint32_t>(session_generation >> 32);
    if (session_generation != 0 && bound_generation == 0) {
        bound_generation = 1;
    }
    bus::detail::BusCapabilitiesBuilder builder{capabilities};
    builder.setGeneration(bound_generation);
    auto limitMin = [&](bus::BusLimit limit, uint32_t transport_limit) {
        auto advertised = capabilities.limit(limit);
        builder.setLimit(limit, advertised.has_value() && advertised.value() < transport_limit ? advertised.value()
                                                                                               : transport_limit);
    };
    auto reportedLimitMin = [&](bus::BusLimit limit, uint32_t transport_limit) {
        auto advertised = capabilities.limit(limit);
        if (advertised.has_value()) {
            builder.setLimit(limit, advertised.value() < transport_limit ? advertised.value() : transport_limit);
        }
    };
    if (kind == types::bus_kind_t::I2C) {
        limitMin(bus::BusLimit::MaxAtomicTxBytes, static_cast<uint32_t>(kMaxAtomicI2CTxBase));
        reportedLimitMin(bus::BusLimit::MaxAtomicRxBytes, static_cast<uint32_t>(kMaxTransferRx));
    } else if (kind == types::bus_kind_t::SPI) {
        limitMin(bus::BusLimit::MaxAtomicTxBytes, static_cast<uint32_t>(kMaxAtomicSPITx));
        reportedLimitMin(bus::BusLimit::MaxAtomicRxBytes, static_cast<uint32_t>(kMaxTransferRx));
    }
    Capabilities::BusEntry entry;
    entry.kind            = kind;
    entry.bus_id          = bus_id;
    entry.capabilities    = builder.build();
    entry.i2c_stall_limit = stall;
    return entry;
}

void RemoteBackend::setProxyCapabilities(types::bus_kind_t kind, bus::IBus& proxy,
                                         const Capabilities::BusEntry& metadata) const
{
    const auto& capabilities = metadata.capabilities;
    switch (kind) {
        case types::bus_kind_t::I2C:
            static_cast<i2c::Bus_remote&>(proxy).setRemoteCapabilities(capabilities, metadata.i2c_stall_limit);
            break;
        case types::bus_kind_t::SPI:
            static_cast<spi::Bus_remote&>(proxy).setRemoteCapabilities(capabilities);
            break;
        case types::bus_kind_t::UART:
            static_cast<uart::Bus_remote&>(proxy).setRemoteCapabilities(capabilities);
            break;
        case types::bus_kind_t::I2S:
            static_cast<i2s::Bus_remote&>(proxy).setRemoteCapabilities(capabilities);
            break;
        case types::bus_kind_t::PDM:
            static_cast<pdm::Bus_remote&>(proxy).setRemoteCapabilities(capabilities);
            break;
        default:
            break;
    }
}

result_t<std::unique_ptr<bus::IBus>> RemoteBackend::makeProxyBus(types::bus_kind_t kind, uint8_t bus_id,
                                                                 const bus::IBusConfig& cfg,
                                                                 const std::shared_ptr<RemoteBusLease>& bus_lease)
{
    switch (kind) {
        case types::bus_kind_t::I2C: {
            std::unique_ptr<i2c::Bus_remote> p{new (std::nothrow) i2c::Bus_remote(
                _session, bus_id, static_cast<const i2c::IBusConfig&>(cfg), bus_lease)};
            if (!p) {
                return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            return std::unique_ptr<bus::IBus>{std::move(p)};
        }
        case types::bus_kind_t::SPI: {
            std::unique_ptr<spi::Bus_remote> p{new (std::nothrow) spi::Bus_remote(
                _session, bus_id, static_cast<const spi::IBusConfig&>(cfg), bus_lease)};
            if (!p) {
                return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            return std::unique_ptr<bus::IBus>{std::move(p)};
        }
        case types::bus_kind_t::UART: {
            std::unique_ptr<uart::Bus_remote> p{new (std::nothrow) uart::Bus_remote(
                _session, bus_id, static_cast<const uart::IBusConfig&>(cfg), bus_lease)};
            if (!p) {
                return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            return std::unique_ptr<bus::IBus>{std::move(p)};
        }
        case types::bus_kind_t::I2S: {
            std::unique_ptr<i2s::Bus_remote> p{new (std::nothrow) i2s::Bus_remote(
                _session, bus_id, static_cast<const i2s::IBusConfig&>(cfg), bus_lease)};
            if (!p) {
                return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            return std::unique_ptr<bus::IBus>{std::move(p)};
        }
        case types::bus_kind_t::PDM: {
            std::unique_ptr<pdm::Bus_remote> p{new (std::nothrow) pdm::Bus_remote(
                _session, bus_id, static_cast<const pdm::IBusConfig&>(cfg), bus_lease)};
            if (!p) {
                return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
            return std::unique_ptr<bus::IBus>{std::move(p)};
        }
        default:
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
}

result_t<std::unique_ptr<bus::IBus>> RemoteBackend::makeProxyBusFromPinConfig(
    types::bus_kind_t kind, uint8_t bus_id, data::ConstDataSpan pin_config,
    const std::shared_ptr<RemoteBusLease>& bus_lease)
{
    switch (kind) {
        case types::bus_kind_t::I2C: {
            i2c::IBusConfig cfg;
            auto decoded = bus::WireCodec<i2c::IBusConfig>::decode(pin_config, cfg);
            if (!decoded.has_value()) {
                return lhal::v2::make_unexpected(decoded.error());
            }
            return makeProxyBus(kind, bus_id, cfg, bus_lease);
        }
        case types::bus_kind_t::SPI: {
            spi::IBusConfig cfg;
            auto decoded = bus::WireCodec<spi::IBusConfig>::decode(pin_config, cfg);
            if (!decoded.has_value()) {
                return lhal::v2::make_unexpected(decoded.error());
            }
            return makeProxyBus(kind, bus_id, cfg, bus_lease);
        }
        case types::bus_kind_t::UART: {
            uart::IBusConfig cfg;
            auto decoded = bus::WireCodec<uart::IBusConfig>::decode(pin_config, cfg);
            if (!decoded.has_value()) {
                return lhal::v2::make_unexpected(decoded.error());
            }
            return makeProxyBus(kind, bus_id, cfg, bus_lease);
        }
        case types::bus_kind_t::I2S: {
            i2s::IBusConfig cfg;
            auto decoded = bus::WireCodec<i2s::IBusConfig>::decode(pin_config, cfg);
            if (!decoded.has_value()) {
                return lhal::v2::make_unexpected(decoded.error());
            }
            return makeProxyBus(kind, bus_id, cfg, bus_lease);
        }
        case types::bus_kind_t::PDM: {
            pdm::IBusConfig cfg;
            auto decoded = bus::WireCodec<pdm::IBusConfig>::decode(pin_config, cfg);
            if (!decoded.has_value()) {
                return lhal::v2::make_unexpected(decoded.error());
            }
            return makeProxyBus(kind, bus_id, cfg, bus_lease);
        }
        default:
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
}

result_t<size_t> RemoteBackend::extractPinConfig(types::bus_kind_t kind, const bus::IBusConfig& cfg, uint8_t* out,
                                                 size_t out_size)
{
    switch (kind) {
        case types::bus_kind_t::I2C: {
            const auto& typed = static_cast<const i2c::IBusConfig&>(cfg);
            if (typed.pin_scl < 0 || typed.pin_sda < 0) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            return bus::WireCodec<i2c::IBusConfig>::encode({out, out_size}, typed);
        }
        case types::bus_kind_t::SPI: {
            const auto& typed = static_cast<const spi::IBusConfig&>(cfg);
            if (typed.pin_clk < 0) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            // BusCreate carries only CLK, MOSI and MISO.
            if (typed.pin_dc != -1 || typed.pin_d2 != -1 || typed.pin_d3 != -1 || typed.pin_d4 != -1 ||
                typed.pin_d5 != -1 || typed.pin_d6 != -1 || typed.pin_d7 != -1) {
                return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
            }
            return bus::WireCodec<spi::IBusConfig>::encode({out, out_size}, typed);
        }
        case types::bus_kind_t::UART: {
            const auto& typed = static_cast<const uart::IBusConfig&>(cfg);
            if (typed.pin_rts != -1 || typed.pin_cts != -1) {
                return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
            }
            return bus::WireCodec<uart::IBusConfig>::encode({out, out_size}, typed);
        }
        case types::bus_kind_t::I2S: {
            using Codec = bus::WireCodec<i2s::IBusConfig>;
            if (out_size < Codec::kSize) {
                return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
            }
            const auto& typed = static_cast<const i2s::IBusConfig&>(cfg);
            if (typed.pin_bclk < 0 || typed.pin_ws < 0 || (typed.pin_dout < 0 && typed.pin_din < 0)) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            if (typed.pin_mclk != -1) {
                return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
            }
            return Codec::encode({out, out_size}, typed);
        }
        case types::bus_kind_t::PDM: {
            using Codec = bus::WireCodec<pdm::IBusConfig>;
            if (out_size < Codec::kSize) {
                return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
            }
            const auto& typed = static_cast<const pdm::IBusConfig&>(cfg);
            if (typed.pin_clk < 0 || typed.pin_din < 0 || typed.rx_buffer_size == 0) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
            }
            return Codec::encode({out, out_size}, typed);
        }
        default:
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
}

result_t<size_t> RemoteBackend::extractPinConfigFromLogical(types::bus_kind_t kind, const void* config, uint8_t* out,
                                                            size_t out_size)
{
    switch (kind) {
        case types::bus_kind_t::I2C: {
            const auto& logical = *static_cast<const i2c::LogicalBusConfig*>(config);
            i2c::IBusConfig cfg;
            cfg.pin_scl = logical.pin_scl;
            cfg.pin_sda = logical.pin_sda;
            return extractPinConfig(kind, cfg, out, out_size);
        }
        case types::bus_kind_t::SPI: {
            const auto& logical = *static_cast<const spi::LogicalBusConfig*>(config);
            spi::IBusConfig cfg;
            spi::BusTraits::applyAdopt(cfg, logical);
            return extractPinConfig(kind, cfg, out, out_size);
        }
        case types::bus_kind_t::UART: {
            const auto& logical = *static_cast<const uart::LogicalBusConfig*>(config);
            uart::IBusConfig cfg;
            cfg.pin_tx = logical.pin_tx;
            cfg.pin_rx = logical.pin_rx;
            return extractPinConfig(kind, cfg, out, out_size);
        }
        case types::bus_kind_t::I2S: {
            const auto& logical = *static_cast<const i2s::LogicalBusConfig*>(config);
            i2s::IBusConfig cfg;
            cfg.pin_bclk = logical.pin_bclk;
            cfg.pin_ws   = logical.pin_ws;
            cfg.pin_dout = logical.pin_dout;
            cfg.pin_din  = logical.pin_din;
            return extractPinConfig(kind, cfg, out, out_size);
        }
        case types::bus_kind_t::PDM: {
            const auto& logical = *static_cast<const pdm::LogicalBusConfig*>(config);
            pdm::IBusConfig cfg;
            cfg.pin_clk = logical.pin_clk;
            cfg.pin_din = logical.pin_din;
            return extractPinConfig(kind, cfg, out, out_size);
        }
        default:
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
}

uint8_t RemoteBackend::allocateBusId(types::bus_kind_t kind)
{
    return _bus_ids ? _bus_ids->reserve(kind) : 0xFF;
}

void RemoteBackend::freeBusId(types::bus_kind_t kind, uint8_t bus_id)
{
    if (_bus_ids) {
        _bus_ids->release(kind, bus_id);
    }
}

}  // namespace lhal::v2::remote

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_BACKEND_INL_
