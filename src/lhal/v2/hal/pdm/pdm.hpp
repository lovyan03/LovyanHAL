// SPDX-License-Identifier: MIT
#ifndef LHAL_PDM_PDM_HPP_
#define LHAL_PDM_PDM_HPP_

#include "../bus/wire_codec.hpp"
#include "../bus/bus.hpp"
#include "../bus/bus_handle.hpp"
#include "../bus/bus_view.hpp"
#include "../bus/managed_facade.hpp"
#include "../data.hpp"
#include "../data/stream.hpp"

#include <memory>
#include <new>
#include <utility>

namespace lhal::v2::pdm {

namespace detail {
class ScopedReadTimeout;
}

/*! @brief Opaque 8-byte handle to a PDM bus owned by the global bus registry. */
using BusHandle = bus::TypedBusHandle<types::bus_kind_t::PDM, bus::BusRole::Master>;

/*!
  @brief PDM RX wiring and DMA configuration.

  The initial API is intentionally one-line PCM capture: CLK and DIN are
  required, the controller is clock master, and the backend converts PDM to
  signed 16-bit mono PCM. Raw PDM, TX, and multiple DIN lines are separate
  future capabilities rather than mode fields with ambiguous semantics.
 */
struct IBusConfig : public bus::IBusConfig {
    types::gpio_number_t pin_clk = -1;
    types::gpio_number_t pin_din = -1;
    size_t rx_buffer_size        = 8192;

    constexpr IBusConfig() : bus::IBusConfig{types::bus_kind_t::PDM}
    {
    }

    /*! @brief Set the clock pin. */
    constexpr IBusConfig& setPinClk(types::gpio_number_t value) &
    {
        pin_clk = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinClk(types::gpio_number_t value) &&
    {
        return std::move(setPinClk(value));
    }

    /*! @brief Set the data input pin. */
    constexpr IBusConfig& setPinDin(types::gpio_number_t value) &
    {
        pin_din = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setPinDin(types::gpio_number_t value) &&
    {
        return std::move(setPinDin(value));
    }

    /*! @brief Set the receive buffer size in bytes. */
    constexpr IBusConfig& setRxBufferSize(size_t value) &
    {
        rx_buffer_size = value;
        return *this;
    }

    /*! @overload */
    constexpr IBusConfig setRxBufferSize(size_t value) &&
    {
        return std::move(setRxBufferSize(value));
    }
};

}  // namespace lhal::v2::pdm

namespace lhal::v2::bus {

template <>
struct WireCodec<pdm::IBusConfig> {
    using Config                        = pdm::IBusConfig;
    static constexpr size_t kSize       = 5;
    static constexpr size_t kBufferUnit = 1024;

    static result_t<size_t> encode(data::DataSpan dst, const Config& cfg)
    {
        if (dst.data == nullptr || dst.size < kSize) {
            return lhal::v2::make_unexpected(error::error_t::BUFFER_OVERFLOW);
        }
        wire::putI16(dst.data, cfg.pin_clk);
        wire::putI16(dst.data + 2, cfg.pin_din);
        dst.data[4] = wire::bufferUnits<kBufferUnit>(cfg.rx_buffer_size);
        return kSize;
    }

    static result_t<void> decode(data::ConstDataSpan src, Config& cfg)
    {
        if (src.data == nullptr || src.size < kSize) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        cfg.pin_clk        = wire::getI16(src.data);
        cfg.pin_din        = wire::getI16(src.data + 2);
        cfg.rx_buffer_size = static_cast<size_t>(src.data[4]) * kBufferUnit;
        return {};
    }

private:
    // This tracks both wire fields and fields intentionally kept local.
    struct ConfigLayout : IBusConfig {
        decltype(Config::pin_clk) pin_clk;
        decltype(Config::pin_din) pin_din;
        decltype(Config::rx_buffer_size) rx_buffer_size;
    };
    static_assert(sizeof(Config) == sizeof(ConfigLayout), "Review the wire codec after changing the config");
};

}  // namespace lhal::v2::bus

namespace lhal::v2::pdm {

/*! @brief Variant-independent portable PDM bus configuration. */
using BusConfig = IBusConfig;

struct LogicalBusConfig {
    types::gpio_number_t pin_clk = -1;
    types::gpio_number_t pin_din = -1;
    types::AllocationIntent intent{};

    constexpr LogicalBusConfig()
    {
    }

    /*! @brief Set the clock pin. */
    constexpr LogicalBusConfig& setPinClk(types::gpio_number_t value) &
    {
        pin_clk = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setPinClk(types::gpio_number_t value) &&
    {
        return std::move(setPinClk(value));
    }

    /*! @brief Set the data input pin. */
    constexpr LogicalBusConfig& setPinDin(types::gpio_number_t value) &
    {
        pin_din = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setPinDin(types::gpio_number_t value) &&
    {
        return std::move(setPinDin(value));
    }

    /*! @brief Set the bus allocation intent. */
    constexpr LogicalBusConfig& setIntent(types::AllocationIntent value) &
    {
        intent = value;
        return *this;
    }

    /*! @overload */
    constexpr LogicalBusConfig setIntent(types::AllocationIntent value) &&
    {
        return std::move(setIntent(value));
    }
};

/*! @brief Per-read PCM format and timeout. Only 16-bit mono is accepted. */
struct AccessConfig : public bus::IWaitAccessConfig {
    uint32_t sample_rate_hz = 16000;
    bus::Wait read_timeout  = bus::WaitFor::ms(1000);
    uint8_t bits_per_sample = 16;
    uint8_t channels        = 1;

    // Checked before configuring a backend; finite waits never saturate.
    constexpr bool ioWaitsRepresentable() const
    {
        return bus::detail::waitFitsMilliseconds(read_timeout);
    }

    constexpr AccessConfig() : bus::IWaitAccessConfig{types::bus_kind_t::PDM}
    {
    }

    /*! @brief Set the bus or channel acquisition wait. */
    constexpr AccessConfig& setLockWait(bus::Wait value) &
    {
        lock_wait = value;
        return *this;
    }

    /*! @overload */
    constexpr AccessConfig setLockWait(bus::Wait value) &&
    {
        return std::move(setLockWait(value));
    }

    /*! @brief Set the sample rate in Hz. */
    constexpr AccessConfig& setSampleRateHz(uint32_t value) &
    {
        sample_rate_hz = value;
        return *this;
    }

    /*! @overload */
    constexpr AccessConfig setSampleRateHz(uint32_t value) &&
    {
        return std::move(setSampleRateHz(value));
    }

    /*! @brief Set the wait for received data. */
    constexpr AccessConfig& setReadTimeout(bus::Wait value) &
    {
        read_timeout = value;
        return *this;
    }

    /*! @overload */
    constexpr AccessConfig setReadTimeout(bus::Wait value) &&
    {
        return std::move(setReadTimeout(value));
    }

    /*! @brief Set the number of bits per audio sample (16). */
    constexpr AccessConfig& setBitsPerSample(uint8_t value) &
    {
        bits_per_sample = value;
        return *this;
    }

    /*! @overload */
    constexpr AccessConfig setBitsPerSample(uint8_t value) &&
    {
        return std::move(setBitsPerSample(value));
    }

    /*! @brief Set the number of audio channels (currently 1). */
    constexpr AccessConfig& setChannels(uint8_t value) &
    {
        channels = value;
        return *this;
    }

    /*! @overload */
    constexpr AccessConfig setChannels(uint8_t value) &&
    {
        return std::move(setChannels(value));
    }
};

}  // namespace lhal::v2::pdm

namespace lhal::v2::bus {

template <>
struct WireCodec<pdm::AccessConfig> {
    using Config                               = pdm::AccessConfig;
    static constexpr size_t kSize              = 10;
    static constexpr size_t kReadTimeoutOffset = 4;
    static_assert(kReadTimeoutOffset + 4 <= kSize, "pdm field must fit the config payload");

    // The destination must have room for kSize bytes.
    static void encode(uint8_t* dst, const Config& cfg)
    {
        wire::putU32(dst, cfg.sample_rate_hz);
        wire::putU32(dst + kReadTimeoutOffset, bus::detail::waitMilliseconds(cfg.read_timeout));
        dst[8] = cfg.bits_per_sample;
        dst[9] = cfg.channels;
    }

    static result_t<void> decode(data::ConstDataSpan src, Config& cfg)
    {
        if (src.data == nullptr || src.size < kSize) {
            return lhal::v2::make_unexpected(error::error_t::PROTOCOL_ERROR);
        }
        decodePrefix(src, cfg);
        return {};
    }

    // BusConfigure historically applies only the fields present in a short payload.
    static void decodePrefix(data::ConstDataSpan src, Config& cfg)
    {
        wire::FieldReader r{src};
        (void)(r.u32(cfg.sample_rate_hz) && r.u32(cfg.read_timeout) && r.u8(cfg.bits_per_sample) && r.u8(cfg.channels));
    }

    static bool timeoutsExceed(data::ConstDataSpan src, uint32_t limit)
    {
        return wire::u32FieldExceeds(src, kReadTimeoutOffset, limit);
    }

private:
    // Revisit this codec if the config grows. This mirrors the current ABI
    // with the target's member types and alignment, including local base state.
    struct ConfigLayout : IWaitAccessConfig {
        decltype(Config::sample_rate_hz) sample_rate_hz;
        decltype(Config::read_timeout) read_timeout;
        decltype(Config::bits_per_sample) bits_per_sample;
        decltype(Config::channels) channels;
    };
    static_assert(sizeof(Config) == sizeof(ConfigLayout), "Review the wire codec after changing the config");
};

}  // namespace lhal::v2::bus

namespace lhal::v2::pdm {

struct IBus;

/*! @brief RX-only PDM PCM stream accessor. */
struct RxAccessor : public bus::IAccessor, public data::StreamReader {
    RxAccessor(IBus& bus, const AccessConfig& access_config);
    /*!
      @brief Co-owning construction from a shared bus the caller owns.

      For a directly constructed bus held in a `shared_ptr`: the accessor
      shares ownership so the bus outlives it. `DefaultHal.PDM.acquire(cfg)`
      returns a `BusHandle` instead; bind to it with the handle overload.
     */
    RxAccessor(std::shared_ptr<IBus> bus, const AccessConfig& access_config);
    /*!
      @brief Construct bound to a registry-owned bus through its handle.

      Same contract as `i2c::MasterAccessor`: only the handle is kept, and each
      Access enters the registry's lifetime gate, so after the bus is closed
      `beginAccess()` and any one-shot sugar that reaches Access open return
      `CLOSED` (argument/config validation still runs first).
     */
    RxAccessor(const BusHandle& bus, const AccessConfig& access_config);
    /*! @brief Ends an Access still open on a handle-bound accessor. */
    ~RxAccessor() override;
    RxAccessor() : _context{makeOperationContext(bus::detail::AccessConfigFactory::unconfigured<AccessConfig>())}
    {
    }
    explicit RxAccessor(const AccessConfig& access_config) : _context{makeOperationContext(access_config)}
    {
    }

    [[nodiscard]] result_t<void> bind(IBus& bus);
    /*!
      @brief Bind (or rebind) through a handle; `INVALID_ARGUMENT` for an invalid
             handle, `INVALID_STATE` while an Access is open.
     */
    [[nodiscard]] result_t<void> bind(const BusHandle& bus);
    /*! @brief Drop the binding (handle or reference); `INVALID_STATE` while an Access is open. */
    [[nodiscard]] result_t<void> unbind(void);
    /*! @brief The bound handle, or an invalid handle when bound by reference or unbound. */
    BusHandle handle(void) const
    {
        return BusHandle{_handle};
    }
    const AccessConfig& getConfig() const override
    {
        return _context.config;
    }
    IBus& getBus() const;
    [[nodiscard]] result_t<void> setConfig(const AccessConfig& cfg);
    [[nodiscard]] result_t<void> beginAccess();
    [[nodiscard]] result_t<void> beginAccess(bus::Wait wait);
    [[nodiscard]] result_t<void> endAccess();

private:
    friend struct bus::detail::AccessEnd;
    friend class detail::ScopedReadTimeout;
    bus::EndResult endAccessInternal();

public:
    bool inAccess() const
    {
        return _inOperationAccess();
    }
    [[nodiscard]] result_t<bus::TransferStatus> getLastTransferStatus() const;
    [[nodiscard]] result_t<size_t> read(data::DataSpan dst_bytes) override;
    [[nodiscard]] result_t<size_t> read(data::Sink& dst, size_t len);
    [[nodiscard]] result_t<size_t> read(uint8_t* dst, size_t len);
    [[nodiscard]] result_t<size_t> readableBytes() override;

private:
    result_t<size_t> readInCurrentAccess(data::Sink& dst, size_t len);
    void recordTransferResult(const result_t<size_t>& result, size_t requested);

    bus::OperationContext<AccessConfig> _context;
    bus::TransferStatus _last_transfer_status{};
    uint32_t _next_transfer_id = 0;
};

namespace detail {

/*! @brief Internal per-call RX timeout override that also works inside an open Access. */
class ScopedReadTimeout {
public:
    ScopedReadTimeout(RxAccessor& accessor, bus::Wait timeout);
    ~ScopedReadTimeout();

    ScopedReadTimeout(const ScopedReadTimeout&)            = delete;
    ScopedReadTimeout& operator=(const ScopedReadTimeout&) = delete;

private:
    RxAccessor& _accessor;
    bus::Wait _saved;
};

}  // namespace detail

struct IBus : public bus::IBus {
    const IBusConfig& getConfig() const override
    {
        return _config;
    }
    result_t<void> beginOperation(bus::OperationContext<AccessConfig>& context);
    result_t<void> endOperation(bus::OperationContext<AccessConfig>& context);
    [[nodiscard]] result_t<size_t> read(bus::OperationContext<AccessConfig>& context, data::Sink* dst, size_t len);
    [[nodiscard]] result_t<size_t> readableBytes(bus::OperationContext<AccessConfig>& context);

protected:
    virtual result_t<void> beginOperationBackend(bus::OperationContext<AccessConfig>& context);
    virtual result_t<void> endOperationBackend(bus::OperationContext<AccessConfig>& context);
    virtual result_t<size_t> readBackend(bus::OperationContext<AccessConfig>& context, data::Sink* dst, size_t len);
    virtual result_t<size_t> readableBytesBackend(bus::OperationContext<AccessConfig>& context);

    static result_t<void> beginOperationOn(IBus& backend, bus::OperationContext<AccessConfig>& context)
    {
        return backend.beginOperationBackend(context);
    }
    static result_t<void> endOperationOn(IBus& backend, bus::OperationContext<AccessConfig>& context)
    {
        return backend.endOperationBackend(context);
    }
    static result_t<size_t> readOn(IBus& backend, bus::OperationContext<AccessConfig>& context, data::Sink* dst,
                                   size_t len)
    {
        return backend.readBackend(context, dst, len);
    }
    static result_t<size_t> readableBytesOn(IBus& backend, bus::OperationContext<AccessConfig>& context)
    {
        return backend.readableBytesBackend(context);
    }

    IBusConfig _config;
    bus::OperationSlot _operation_slot;
};

inline result_t<void> RxAccessor::bind(IBus& bus)
{
    if (inAccess()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    // Same refusal as the handle paths: a gate entry that is still open (an
    // Access being opened, or kept after a failed unlock) must not be dropped.
    auto unbound = _unbindAny();
    if (!unbound.has_value()) {
        return unbound;
    }
    _bindBus(bus);
    return {};
}

/*!
  @brief Provider behind `BusView::acquire(cfg, native::borrowed(...))` and
         `BusView::acquire(cfg, native::managed(...))`.

  Chosen by the type of the native resource alone, not by the provider that
  serves the portable `acquire(cfg)`. Every framework header enabled in the
  build specializes this template for the native types it accepts, so the
  native resources of several frameworks can be acquired in one build. A
  policy that no enabled framework accepts uses this definition and returns
  `UNSUPPORTED`.
 */
template <class Policy>
struct NativeProvider {
    /*! @brief Present only on this primary template: a policy that has it is one no framework accepts. */
    using primary_template = void;
    static result_t<bus::BusHandleToken> acquire(bus::IHalBackend&, const IBusConfig&, Policy, bool* = nullptr)
    {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
};
struct Bus;

struct BusTraits {
    using IBus             = pdm::IBus;
    using BusHandle        = pdm::BusHandle;
    using IBusConfig       = pdm::IBusConfig;
    using LogicalBusConfig = pdm::LogicalBusConfig;
    using BusType          = Bus;
    template <class Policy>
    using NativeProvider = pdm::NativeProvider<Policy>;

    static constexpr types::bus_kind_t KIND  = types::bus_kind_t::PDM;
    static constexpr bool MANAGED_ALLOCATION = false;

    static bus::ResourceKey identityFromConfig(const IBusConfig& cfg)
    {
        return bus::ResourceKey::fromPins(KIND, {cfg.pin_clk, cfg.pin_din});
    }
    static IBusConfig portableConfig(const LogicalBusConfig& req)
    {
        return IBusConfig{}.setPinClk(req.pin_clk).setPinDin(req.pin_din);
    }
    static bus::ResourceKey identityFromLogical(const LogicalBusConfig& cfg)
    {
        return bus::ResourceKey::fromPins(KIND, {cfg.pin_clk, cfg.pin_din});
    }
    static bool configCompatible(const IBusConfig& current, const IBusConfig& requested)
    {
        return current.pin_clk == requested.pin_clk && current.pin_din == requested.pin_din &&
               current.rx_buffer_size == requested.rx_buffer_size;
    }
    /*! @brief Pull-registration hook (see `i2c::BusTraits::registerLocalPortable`). */
    static result_t<void> registerLocalPortable(bus::LocalBackend& backend);
};

struct Bus : public bus::FacadeCore<BusTraits> {
    [[nodiscard]] result_t<void> init(const IBusConfig& config);

protected:
    result_t<void> beginOperationBackend(bus::OperationContext<AccessConfig>& context) override
    {
        return forwardBackend([&](IBus& backend) { return beginOperationOn(backend, context); });
    }
    result_t<void> endOperationBackend(bus::OperationContext<AccessConfig>& context) override
    {
        return forwardBackend([&](IBus& backend) { return endOperationOn(backend, context); });
    }
    result_t<size_t> readBackend(bus::OperationContext<AccessConfig>& context, data::Sink* dst, size_t len) override
    {
        return forwardBackend([&](IBus& backend) { return readOn(backend, context, dst, len); });
    }
    result_t<size_t> readableBytesBackend(bus::OperationContext<AccessConfig>& context) override
    {
        return forwardBackend([&](IBus& backend) { return readableBytesOn(backend, context); });
    }
};

class BusView : public bus::BusViewCore<BusTraits> {
public:
    using bus::BusViewCore<BusTraits>::BusViewCore;
};

using BusGroup = bus::BusGroup<IBus>;

}  // namespace lhal::v2::pdm

#endif  // LHAL_PDM_PDM_HPP_
