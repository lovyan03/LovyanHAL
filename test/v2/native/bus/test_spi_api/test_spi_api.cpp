// SPDX-License-Identifier: MIT
#include "support/transfer_result_assert.hpp"
#include <LovyanHAL.hpp>
#include <gtest/gtest.h>
#include "support/default_hal.hpp"
#include "support/gtest_watchdog.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <type_traits>
#include <vector>

using ::lhal::v2::result_t;

namespace {

namespace spi     = lhal::v2::spi;
namespace bus     = lhal::v2::bus;
namespace data    = lhal::v2::data;
namespace error   = lhal::v2::error;
namespace gpio    = lhal::v2::gpio;
namespace service = lhal::v2::service;
namespace types   = lhal::v2::types;

class StubIBus : public spi::IBus {
public:
    struct Call {
        const bus::IAccessor* owner = nullptr;
        spi::MasterAccessConfig cfg{};
        spi::TransferDesc desc;
        std::vector<uint8_t> tx;
        size_t rx_len = 0;
    };

    // The fake uses the same portable kind config as production providers.
    result_t<void> init(const spi::IBusConfig& config)
    {
        _config = config;
        return {};
    }

    result_t<void> lockFor(bus::IAccessor& owner)
    {
        return acquireAccessLock(owner, 0);
    }

    result_t<void> unlockFor(bus::IAccessor& owner)
    {
        return releaseAccessLock(owner);
    }

protected:
    result_t<void> beginOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        if (fail_begin_transaction) {
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::NOT_IMPLEMENTED);
        }
        auto* owner     = &bus::OperationSlot::contextOwner(context);
        const auto& cfg = context.config;
        transaction_owners.push_back(owner);
        transaction_cfgs.push_back(cfg);
        ++begin_transaction_count;
        return {};
    }

    result_t<void> endOperationBackend(bus::OperationContext<spi::MasterAccessConfig>& context) override
    {
        auto result = [&]() -> result_t<void> {
            auto* owner     = &bus::OperationSlot::contextOwner(context);
            const auto& cfg = context.config;
            transaction_owners.push_back(owner);
            transaction_cfgs.push_back(cfg);
            ++end_transaction_count;
            if (fail_end_operation) {
                return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
            }
            return {};
        }();
        context.runtime.ending =
            result.has_value() ? ::lhal::v2::bus::EndState::Released : ::lhal::v2::bus::EndState::Unknown;
        return result;
    }

    result_t<void> transferBackend(bus::OperationContext<spi::MasterAccessConfig>& context,
                                   const spi::TransferDesc& desc, data::Source* tx, size_t tx_len, data::Sink* rx,
                                   size_t rx_len) override
    {
        auto* owner     = &bus::OperationSlot::contextOwner(context);
        const auto& cfg = context.config;
        if (fail_transfer) {
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
        }
        Call call;
        call.owner = owner;
        call.cfg   = cfg;
        call.desc  = desc;
        last_totals.clear();

        size_t tx_remaining = tx_len;
        if (tx != nullptr && tx_remaining > 0) {
            while (!tx->eof() && tx_remaining > 0) {
                auto span = tx->peek(std::min<size_t>(16, tx_remaining));
                if (!span.has_value()) {
                    return lhal::v2::make_unexpected(span.error());
                }
                if (span->size == 0) {
                    break;
                }
                call.tx.insert(call.tx.end(), span->data, span->data + span->size);
                auto adv = tx->advance(span->size);
                if (!adv.has_value()) {
                    return lhal::v2::make_unexpected(adv.error());
                }
                tx_remaining -= span->size;
                last_totals.tx += span->size;
            }
        }

        size_t rx_remaining = rx_len;
        if (rx != nullptr && rx_remaining > 0) {
            uint8_t next = rx_seed;
            while (!rx->closed() && rx_remaining > 0) {
                auto span = rx->reserve(std::min<size_t>(16, rx_remaining));
                if (!span.has_value()) {
                    return lhal::v2::make_unexpected(span.error());
                }
                if (span->size == 0) {
                    break;
                }
                for (size_t i = 0; i < span->size; ++i) {
                    span->data[i] = next++;
                }
                call.rx_len += span->size;
                auto commit = rx->commit(span->size);
                if (!commit.has_value()) {
                    return lhal::v2::make_unexpected(commit.error());
                }
                rx_remaining -= span->size;
                last_totals.rx += span->size;
            }
        }

        calls.push_back(call);
        has_wait_totals = true;
        return {};
    }

    result_t<bus::TransferTotals> waitTransferBackend(bus::OperationContext<spi::MasterAccessConfig>&) override
    {
        if (fail_wait) {
            return lhal::v2::make_unexpected(lhal::v2::error::error_t::IO_ERROR);
        }
        auto totals = last_totals;
        last_totals.clear();
        has_wait_totals = false;
        return totals;
    }

    bool transferBusyBackend(bus::OperationContext<spi::MasterAccessConfig>&) override
    {
        return busy;
    }

public:
    bool fail_begin_transaction = false;
    bool fail_transfer          = false;
    bool fail_end_operation     = false;
    bool fail_wait              = false;
    bool busy                   = false;

    std::vector<Call> calls;
    std::vector<const bus::IAccessor*> transaction_owners;
    std::vector<spi::MasterAccessConfig> transaction_cfgs;
    size_t begin_transaction_count = 0;
    size_t end_transaction_count   = 0;
    uint8_t rx_seed                = 0x40;
    bus::TransferTotals last_totals{};
    bool has_wait_totals = false;
};

class InspectableSpiAccessor : public spi::MasterAccessor {
public:
    using spi::MasterAccessor::MasterAccessor;

    bus::OperationRuntime& runtime()
    {
        return spi::detail::MasterAccessorTestAccess::runtime(*this);
    }

    result_t<void> beginOn(spi::IBus& bus)
    {
        return spi::detail::MasterAccessorTestAccess::beginOn(bus, *this);
    }

    result_t<void> transferOn(spi::IBus& bus, const spi::TransferDesc& desc)
    {
        return spi::detail::MasterAccessorTestAccess::transferOn(bus, *this, desc);
    }

    bus::OperationContext<spi::MasterAccessConfig> makeContext(const spi::MasterAccessConfig& cfg)
    {
        return makeOperationContext(cfg);
    }
};

using SpiContext = bus::OperationContext<spi::MasterAccessConfig>;
static_assert(!std::is_default_constructible_v<SpiContext>);
static_assert(!std::is_constructible_v<SpiContext, const spi::MasterAccessConfig&>);
static_assert(!std::is_copy_constructible_v<SpiContext>);
static_assert(!std::is_copy_assignable_v<SpiContext>);
static_assert(!std::is_move_constructible_v<SpiContext>);
static_assert(!std::is_move_assignable_v<SpiContext>);
static_assert(sizeof(SpiContext) <= sizeof(spi::MasterAccessConfig) + sizeof(bus::OperationRuntime) +
                                        3 * sizeof(void*) + 2 * sizeof(uint32_t));

TEST(SPICheckedFacade, RejectsInactiveEndedWrongBusAndWrongAccessorContexts)
{
    StubIBus first_bus;
    StubIBus second_bus;
    InspectableSpiAccessor first{first_bus, spi::MasterAccessConfig{}};
    InspectableSpiAccessor second{first_bus, spi::MasterAccessConfig{}};

    auto inactive = first.transferOn(first_bus, spi::TransferDesc{});
    ASSERT_FALSE(inactive.has_value());
    EXPECT_EQ(inactive.error(), error::error_t::INVALID_STATE);

    first.runtime().begin(0, ::lhal::v2::bus::WaitFor::us(0), bus::OperationMode::TxRx);
    ASSERT_TRUE(first_bus.lockFor(second).has_value());
    auto wrong_accessor = first.beginOn(first_bus);
    ASSERT_FALSE(wrong_accessor.has_value());
    EXPECT_EQ(wrong_accessor.error(), error::error_t::INVALID_STATE);
    ASSERT_TRUE(first_bus.unlockFor(second).has_value());

    ASSERT_TRUE(first.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    auto wrong_bus = first.transferOn(second_bus, spi::TransferDesc{});
    ASSERT_FALSE(wrong_bus.has_value());
    EXPECT_EQ(wrong_bus.error(), error::error_t::INVALID_STATE);
    ASSERT_TRUE(first.endAccess().has_value());

    auto ended = first.transferOn(first_bus, spi::TransferDesc{});
    ASSERT_FALSE(ended.has_value());
    EXPECT_EQ(ended.error(), error::error_t::INVALID_STATE);
}

TEST(SPICheckedFacade, DirectBeginRejectsAnInvalidConfigurationBeforeTheBackend)
{
    // The accessor checks its configuration before it takes the bus lock and
    // skips the bus-side repeat. A direct caller of the public bus entry has
    // no such check behind it, so the entry keeps its own.
    StubIBus stub;
    ASSERT_TRUE(stub.init(spi::IBusConfig{}).has_value());
    const auto invalid_cfg = spi::MasterAccessConfig{}.setDcMode(static_cast<spi::DcMode>(3));
    InspectableSpiAccessor invalid{stub, invalid_cfg};
    auto invalid_ctx = invalid.makeContext(invalid_cfg);
    invalid_ctx.runtime.begin(0, ::lhal::v2::bus::WaitFor::us(0), bus::OperationMode::TxRx);
    ASSERT_TRUE(stub.lockFor(invalid).has_value());
    auto rejected = stub.beginOperation(invalid_ctx);
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(stub.begin_transaction_count, 0u);
    ASSERT_TRUE(stub.unlockFor(invalid).has_value());

    // Control: the same direct call with a valid configuration reaches the backend.
    InspectableSpiAccessor valid{stub, spi::MasterAccessConfig{}};
    auto valid_ctx = valid.makeContext(spi::MasterAccessConfig{});
    valid_ctx.runtime.begin(0, ::lhal::v2::bus::WaitFor::us(0), bus::OperationMode::TxRx);
    ASSERT_TRUE(stub.lockFor(valid).has_value());
    auto begun = stub.beginOperation(valid_ctx);
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());
    EXPECT_EQ(stub.begin_transaction_count, 1u);
    auto ended = stub.endOperation(valid_ctx);
    EXPECT_TRUE(ended.has_value()) << "err=" << error::toString(ended.error());
    ASSERT_TRUE(stub.unlockFor(valid).has_value());
}

TEST(SPICheckedFacade, DirectTransferRejectsMutatedInvalidConfigWithoutOverride)
{
    // A direct caller owns its OperationContext and can mutate config after
    // beginOperation(). The public IBus::transfer() must still reject an
    // invalid shape even when desc.override_line_widths is false.
    StubIBus stub;
    ASSERT_TRUE(stub.init(spi::IBusConfig{}).has_value());
    InspectableSpiAccessor direct{stub, spi::MasterAccessConfig{}};
    auto ctx = direct.makeContext(spi::MasterAccessConfig{});
    ctx.runtime.begin(0, ::lhal::v2::bus::WaitFor::us(0), bus::OperationMode::TxRx);
    ASSERT_TRUE(stub.lockFor(direct).has_value());
    ASSERT_TRUE(stub.beginOperation(ctx).has_value());

    ctx.config.dc_mode = static_cast<spi::DcMode>(3);
    auto rejected      = stub.transfer(ctx, spi::TransferDesc{}, nullptr, 0, nullptr, 0);
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_TRUE(stub.calls.empty());

    ASSERT_TRUE(stub.endOperation(ctx).has_value());
    ASSERT_TRUE(stub.unlockFor(direct).has_value());
}

TEST(SPICheckedFacade, RejectsOldGenerationAndStillRecoversTheSlotAndLock)
{
    StubIBus bus;
    InspectableSpiAccessor accessor{bus, spi::MasterAccessConfig{}};

    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    const auto registered_generation = accessor.runtime().generation;
    ++accessor.runtime().generation;
    auto stale = accessor.transferOn(bus, spi::TransferDesc{});
    ASSERT_FALSE(stale.has_value());
    EXPECT_EQ(stale.error(), error::error_t::INVALID_STATE);
    auto ended = accessor.endAccess();
    ASSERT_FALSE(ended.has_value());
    EXPECT_EQ(lhal_test_support::resultOperation(ended), error::error_t::INVALID_STATE);

    EXPECT_FALSE(accessor.inAccess());

    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    EXPECT_GT(accessor.runtime().generation, registered_generation);
    EXPECT_TRUE(accessor.endAccess().has_value());
}

TEST(SPICheckedFacade, BeginAndEndFailuresDoNotLeaveReusableFalseAuthority)
{
    StubIBus bus;
    InspectableSpiAccessor accessor{bus, spi::MasterAccessConfig{}};

    bus.fail_begin_transaction = true;
    auto failed_begin          = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(failed_begin.has_value());
    EXPECT_EQ(failed_begin.error(), error::error_t::NOT_IMPLEMENTED);
    EXPECT_FALSE(accessor.inAccess());

    bus.fail_begin_transaction = false;
    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    bus.fail_end_operation = true;
    auto failed_end        = accessor.endAccess();
    ASSERT_FALSE(failed_end.has_value());
    EXPECT_FALSE(failed_end.has_value());
    EXPECT_EQ(lhal_test_support::resultError(failed_end), error::error_t::IO_ERROR);
    EXPECT_FALSE(accessor.inAccess());

    bus.fail_end_operation = false;
    EXPECT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    EXPECT_TRUE(accessor.endAccess().has_value());
}

TEST(SPICheckedFacade, OneShotDoesNotReportCleanupError)
{
    StubIBus backend;
    spi::MasterAccessConfig cfg{};
    cfg.lock_wait = bus::WaitFor::ms(0);
    spi::MasterAccessor first{backend, cfg}, next{backend, cfg};
    const uint8_t payload[] = {0x42};

    backend.fail_end_operation = true;
    auto written               = first.write(data::ConstDataSpan{payload, sizeof(payload)});
    ASSERT_TRUE(written.has_value()) << error::toString(written.error());
    EXPECT_EQ(*written, sizeof(payload));
    EXPECT_EQ(backend.begin_transaction_count, 1u);

    backend.fail_end_operation = false;
    auto retried               = next.write(data::ConstDataSpan{payload, sizeof(payload)});
    ASSERT_TRUE(retried.has_value()) << error::toString(retried.error());
    EXPECT_EQ(*retried, sizeof(payload));
    EXPECT_EQ(backend.begin_transaction_count, 2u);
}

class RecordingPort : public gpio::IPort {
public:
    enum class Kind : uint8_t { Write, Read, SetMode };
    struct Event {
        types::gpio_number_t gpio_num = -1;
        Kind kind                     = Kind::Write;
        bool value                    = false;
        types::gpio_mode_t mode       = types::gpio_mode_t::Input;
    };

    void clear()
    {
        events.clear();
    }
    void setReadValue(bool value)
    {
        read_value = value;
    }

    std::vector<Event> events;
    bool read_value = false;

protected:
    void _writePinEncoded(uint32_t encoded_num, bool v) override
    {
        events.push_back({static_cast<types::gpio_number_t>(encoded_num), Kind::Write, v, types::gpio_mode_t::Input});
    }
    bool _readPinEncoded(uint32_t encoded_num) override
    {
        events.push_back(
            {static_cast<types::gpio_number_t>(encoded_num), Kind::Read, read_value, types::gpio_mode_t::Input});
        return read_value;
    }
    lhal::v2::result_t<void> _setPinModeEncoded(uint32_t encoded_num, types::gpio_mode_t mode) override
    {
        events.push_back({static_cast<types::gpio_number_t>(encoded_num), Kind::SetMode, false, mode});
        return {};
    }
    types::gpio_local_pin_t _toLocalPin(uint32_t encoded_num) const override
    {
        return static_cast<types::gpio_local_pin_t>(encoded_num);
    }
    uint32_t _fromLocalPin(types::gpio_local_pin_t pin_index) const override
    {
        return pin_index;
    }
};

class RecordingGPIO : public gpio::IGPIO {
public:
    gpio::IPort* portForPin(types::gpio_local_pin_t local_pin) const override
    {
        (void)local_pin;
        return &_port;
    }
    gpio::IPort* getPort(uint8_t port_index) const override
    {
        (void)port_index;
        return &_port;
    }
    uint16_t getPinCount() const override
    {
        return 16;
    }
    uint8_t getPortCount() const override
    {
        return 1;
    }

    mutable RecordingPort _port;
};

class ScopedServiceRunnerClear {
public:
    ScopedServiceRunnerClear()
    {
        (void)lhal::v2::Lovyan_Hal.Services.clear();
    }
    ~ScopedServiceRunnerClear()
    {
        (void)lhal::v2::Lovyan_Hal.Services.clear();
    }
};

class IdleService : public service::IService {
public:
    service::ServicePoll serviceImpl(const service::ServiceContext&) override
    {
        return service::ServiceResult::Idle;
    }
};

class FailingAdvanceSource : public data::Source {
public:
    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        return data::ConstDataSpan{&_byte, max_len == 0 ? 0u : 1u};
    }

    result_t<void> advance(size_t) override
    {
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }

    bool eof() const override
    {
        return false;
    }

private:
    uint8_t _byte = 0xA5;
};

std::vector<std::unique_ptr<IdleService>> fillGlobalServiceRunner()
{
    std::vector<std::unique_ptr<IdleService>> services;
    services.reserve(service::ServiceRunner::kMaxServices);
    for (size_t i = 0; i < service::ServiceRunner::kMaxServices; ++i) {
        services.emplace_back(new IdleService());
        const auto added = lhal::v2::Lovyan_Hal.Services.add(*services.back());
        EXPECT_TRUE(added.has_value()) << "index=" << i << " err=" << error::toString(added.error());
    }
    return services;
}

RecordingGPIO& softwareSpiGPIO()
{
    static RecordingGPIO gpio;
    static bool registered = [] {
        auto r = lhal::v2::Lovyan_Hal.Gpio.addGPIO(&gpio, 42);
        (void)r;
        return true;
    }();
    (void)registered;
    return gpio;
}

types::gpio_number_t softPin(uint8_t local)
{
    return types::makeGpioNumber(42, local);
}

size_t countWrites(const std::vector<RecordingPort::Event>& events, types::gpio_number_t pin, bool value)
{
    const auto local = static_cast<types::gpio_number_t>(types::extractLocalPin(pin));
    return static_cast<size_t>(std::count_if(events.begin(), events.end(), [local, value](const auto& event) {
        return event.kind == RecordingPort::Kind::Write && event.gpio_num == local && event.value == value;
    }));
}

size_t firstWriteIndex(const std::vector<RecordingPort::Event>& events, types::gpio_number_t pin, bool value)
{
    const auto local = static_cast<types::gpio_number_t>(types::extractLocalPin(pin));
    const auto it    = std::find_if(events.begin(), events.end(), [local, value](const auto& event) {
        return event.kind == RecordingPort::Kind::Write && event.gpio_num == local && event.value == value;
    });
    return static_cast<size_t>(std::distance(events.begin(), it));
}

TEST(SPIAccessor, ConfigureBeforeBindInitializesIdlePinWhenBound)
{
    auto& gpio = softwareSpiGPIO();
    gpio._port.clear();
    spi::MasterAccessor accessor;
    spi::MasterAccessConfig cfg{};
    cfg.pin_cs      = softPin(4);
    auto configured = accessor.setConfig(cfg);
    ASSERT_TRUE(configured.has_value()) << error::toString(configured.error());
    EXPECT_TRUE(gpio._port.events.empty());
    StubIBus backend;
    auto bound = accessor.bind(backend);
    ASSERT_TRUE(bound.has_value()) << error::toString(bound.error());
    EXPECT_EQ(countWrites(gpio._port.events, cfg.pin_cs, true), 1u);
    EXPECT_TRUE(accessor.getConfig().configured());
    EXPECT_TRUE(accessor.getConfig().lock_wait.forever());
}

}  // namespace

TEST(MasterAccessConfig, SetupWithDCPinSelectsPinModeAndCommandLength)
{
    spi::AccessConfig cfg{};
    cfg.setupWithPinDc(27).pin_cs = 5;

    EXPECT_EQ(cfg.pin_dc, 27);
    EXPECT_EQ(cfg.dc_mode, spi::DcMode::Pin);
    // Receive stays on MISO; a MOSI-shared panel opts in explicitly.
    EXPECT_EQ(cfg.data_path, spi::DataPath::HalfDuplex);
    EXPECT_TRUE(cfg.line_widths.allSingle());
    EXPECT_EQ(cfg.command_bits, 8);
    EXPECT_EQ(cfg.pin_cs, 5);  // the preset chains into further assignments
}

TEST(MasterAccessConfig, SetupWithDCBitSelectsBitModeAndClearsPin)
{
    spi::AccessConfig cfg{};
    cfg.pin_dc = 27;  // a previously set pin must be cleared by the bit preset
    cfg.setupWithDcBit();

    EXPECT_EQ(cfg.pin_dc, -1);
    EXPECT_EQ(cfg.dc_mode, spi::DcMode::Bit);
    EXPECT_EQ(cfg.data_path, spi::DataPath::HalfDuplex);
    EXPECT_EQ(cfg.command_bits, 8);
}

TEST(MasterAccessor, WriteWrapsTransferAndCopiesTx)
{
    StubIBus bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = 18;
    bus_cfg.pin_mosi = 23;
    ASSERT_TRUE(bus.init(bus_cfg).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.pin_cs = 5;
    cfg.freq   = 40000000;
    spi::MasterAccessor accessor{bus, cfg};

    const uint8_t tx[] = {0x9F, 0x00, 0x01};
    auto result        = accessor.write(tx, sizeof(tx));

    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(bus.calls.size(), 1u);
    EXPECT_EQ(bus.calls[0].owner, &accessor);
    EXPECT_EQ(bus.calls[0].cfg.pin_cs, 5);
    EXPECT_EQ(bus.calls[0].cfg.freq, 40000000u);
    EXPECT_EQ(bus.calls[0].tx, (std::vector<uint8_t>{0x9F, 0x00, 0x01}));
    EXPECT_EQ(bus.calls[0].rx_len, 0u);
}

TEST(MasterAccessor, ReadWrapsTransferAndFillsRx)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessor accessor{bus, spi::MasterAccessConfig{}};
    uint8_t rx[4] = {};
    auto result   = accessor.read(rx, sizeof(rx));

    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result.value(), sizeof(rx));
    EXPECT_EQ((std::vector<uint8_t>{rx, rx + sizeof(rx)}), (std::vector<uint8_t>{0x40, 0x41, 0x42, 0x43}));
    ASSERT_EQ(bus.calls.size(), 1u);
    EXPECT_EQ(bus.calls[0].rx_len, sizeof(rx));
}

TEST(MasterAccessor, WriteSourceLimitsTransferLength)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessor accessor{bus, spi::MasterAccessConfig{}};
    const uint8_t bytes[] = {0x10, 0x11, 0x12, 0x13, 0x14};
    data::MemorySource src{data::ConstDataSpan{bytes, sizeof(bytes)}};

    auto result = accessor.write(src, 3);

    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(bus.calls.size(), 1u);
    EXPECT_EQ(bus.calls[0].tx, (std::vector<uint8_t>{0x10, 0x11, 0x12}));

    auto next = src.peek(8);
    ASSERT_TRUE(next.has_value());
    ASSERT_EQ(next->size, 2u);
    EXPECT_EQ(next->data[0], 0x13);
}

TEST(MasterAccessor, ReadSinkLimitsTransferLength)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessor accessor{bus, spi::MasterAccessConfig{}};
    uint8_t rx[5] = {};
    data::MemorySink sink{data::DataSpan{rx, sizeof(rx)}};

    auto result = accessor.read(sink, 2);

    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result.value(), 2u);
    ASSERT_EQ(bus.calls.size(), 1u);
    EXPECT_EQ(bus.calls[0].rx_len, 2u);
    EXPECT_EQ((std::vector<uint8_t>{rx, rx + sizeof(rx)}), (std::vector<uint8_t>{0x40, 0x41, 0, 0, 0}));
}

TEST(MasterAccessor, SetConfigRejectsWhileAccessIsHeld)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessor accessor{bus, spi::MasterAccessConfig{}};
    ASSERT_TRUE(accessor.beginAccess().has_value());

    spi::MasterAccessConfig next{};
    next.freq   = 2000000;
    auto result = accessor.setConfig(next);

    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), error::error_t::INVALID_STATE);
    ASSERT_TRUE(accessor.endAccess().has_value());
    ASSERT_TRUE(accessor.setConfig(next).has_value());
    EXPECT_EQ(accessor.getConfig().freq, 2000000u);
}

TEST(MasterAccessor, InvalidModeAndOrderAreRejectedBeforeStartingBusOperation)
{
    StubIBus bus;
    auto initialized = bus.init(spi::IBusConfig{});
    ASSERT_TRUE(initialized.has_value()) << error::toString(initialized.error());

    const spi::MasterAccessConfig valid{};
    const auto bad_mode = spi::MasterAccessConfig{}.setSpiMode(static_cast<spi::Mode>(4));
    auto bad_order      = valid;
    bad_order.bit_order = static_cast<spi::BitOrder>(2);

    for (const auto& invalid : {bad_mode, bad_order}) {
        spi::MasterAccessor accessor{bus, valid};
        auto set = accessor.setConfig(invalid);
        ASSERT_FALSE(set.has_value());
        EXPECT_EQ(set.error(), error::error_t::INVALID_ARGUMENT);
        EXPECT_EQ(accessor.getConfig().spi_mode, valid.spi_mode);
        EXPECT_EQ(accessor.getConfig().bit_order, valid.bit_order);

        spi::MasterAccessor constructed{bus, invalid};
        const auto begun = constructed.beginAccess(bus::WaitFor::ms(0));
        ASSERT_FALSE(begun.has_value());
        EXPECT_EQ(begun.error(), error::error_t::INVALID_ARGUMENT);
        EXPECT_FALSE(constructed.inAccess());
        EXPECT_EQ(bus.begin_transaction_count, 0u);
    }

    spi::MasterAccessor accessor{bus, valid};
    auto begun = accessor.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());
    auto ended = accessor.endAccess();
    ASSERT_TRUE(ended.has_value()) << error::toString(ended.error());
}

TEST(MasterAccessor, StructurallyInvalidDataShapesAreRejectedBeforeStartingBusOperation)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    const spi::MasterAccessConfig valid{};
    const auto quad                         = spi::LaneWidth::Quad;
    const auto one                          = spi::LaneWidth::Single;
    const spi::MasterAccessConfig invalid[] = {
        // Multi-lane phases need the sequential HalfDuplex path.
        spi::MasterAccessConfig{}.setLineWidths(one, one, quad),
        spi::MasterAccessConfig{}
            .setDataPath(spi::DataPath::HalfDuplexSharedMosi)
            .setLineWidths(spi::LaneWidth::Dual, one, one),
        // The in-band D/C bit is a single-lane framing.
        spi::MasterAccessConfig{}.setupWithDcBit().setLineWidths(one, quad, quad),
        // Values outside each enum.
        spi::MasterAccessConfig{}.setDataPath(static_cast<spi::DataPath>(3)),
        spi::MasterAccessConfig{}.setDcMode(static_cast<spi::DcMode>(3)),
        spi::MasterAccessConfig{}
            .setDataPath(spi::DataPath::HalfDuplex)
            .setLineWidths(one, one, static_cast<spi::LaneWidth>(4)),
    };
    for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        SCOPED_TRACE(i);
        spi::MasterAccessor accessor{bus, valid};
        auto set = accessor.setConfig(invalid[i]);
        ASSERT_FALSE(set.has_value());
        EXPECT_EQ(set.error(), error::error_t::INVALID_ARGUMENT);
        EXPECT_EQ(accessor.getConfig().data_path, valid.data_path);
        EXPECT_TRUE(accessor.getConfig().line_widths.allSingle());

        spi::MasterAccessor constructed{bus, invalid[i]};
        const auto begun = constructed.beginAccess(bus::WaitFor::ms(0));
        ASSERT_FALSE(begun.has_value());
        EXPECT_EQ(begun.error(), error::error_t::INVALID_ARGUMENT);
        EXPECT_EQ(bus.begin_transaction_count, 0u);
    }

    // A multi-lane shape on HalfDuplex is structurally valid; whether a
    // backend drives it is that backend's UNSUPPORTED.
    spi::MasterAccessor accessor{bus, valid};
    auto set = accessor.setConfig(spi::MasterAccessConfig{}
                                      .setDataPath(spi::DataPath::HalfDuplex)
                                      .setDcMode(spi::DcMode::Pin)
                                      .setLineWidths(one, quad, quad));
    EXPECT_TRUE(set.has_value()) << error::toString(set.error());
}

TEST(MasterAccessor, TransferLineWidthOverrideIsCheckedAgainstTheAccessor)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());
    const uint8_t tx[] = {0x5A};

    spi::MasterAccessor full{bus, spi::MasterAccessConfig{}};
    ASSERT_TRUE(full.beginAccess(bus::WaitFor::ms(0)).has_value());
    spi::TransferDesc quad;
    quad.setLineWidths(spi::LaneWidth::Single, spi::LaneWidth::Single, spi::LaneWidth::Quad);
    auto rejected = full.transfer(quad, data::ConstDataSpan{tx, sizeof(tx)}, data::DataSpan{});
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_TRUE(bus.calls.empty());
    ASSERT_TRUE(full.endAccess().has_value());

    // The same override on a HalfDuplex accessor reaches the backend intact.
    spi::MasterAccessor half{bus, spi::MasterAccessConfig{}.setDataPath(spi::DataPath::HalfDuplex)};
    ASSERT_TRUE(half.beginAccess(bus::WaitFor::ms(0)).has_value());
    auto accepted = half.transfer(quad, data::ConstDataSpan{tx, sizeof(tx)}, data::DataSpan{});
    ASSERT_TRUE(accepted.has_value()) << error::toString(accepted.error());
    ASSERT_TRUE(half.endAccess().has_value());
    ASSERT_EQ(bus.calls.size(), 1u);
    EXPECT_TRUE(bus.calls[0].desc.override_line_widths);
    EXPECT_EQ(bus.calls[0].desc.line_widths.data, spi::LaneWidth::Quad);
}

TEST(TransferDesc, LineWidthsInheritOrOverrideAsOneSet)
{
    const auto cfg = spi::MasterAccessConfig{}
                         .setDataPath(spi::DataPath::HalfDuplex)
                         .setLineWidths(spi::LaneWidth::Single, spi::LaneWidth::Quad, spi::LaneWidth::Quad);

    spi::TransferDesc inherit;
    EXPECT_FALSE(inherit.override_line_widths);
    EXPECT_EQ(spi::detail::effectiveLineWidths(cfg, inherit), cfg.line_widths);

    spi::TransferDesc single;
    single.setLineWidths(spi::PhaseWidths{});
    EXPECT_TRUE(single.override_line_widths);
    // Overriding with all Single replaces the whole set, not just unset phases.
    EXPECT_TRUE(spi::detail::effectiveLineWidths(cfg, single).allSingle());

    spi::TransferDesc mixed;
    mixed.setLineWidths(spi::LaneWidth::Single, spi::LaneWidth::Single, spi::LaneWidth::Octal);
    const spi::PhaseWidths expected{spi::LaneWidth::Single, spi::LaneWidth::Single, spi::LaneWidth::Octal};
    EXPECT_EQ(spi::detail::effectiveLineWidths(cfg, mixed), expected);
    EXPECT_NE(spi::detail::effectiveLineWidths(cfg, mixed), cfg.line_widths);
}

TEST(TransferDesc, SetLineWidthsHasLvalueAndRvalueForms)
{
    // The && form moves the configured descriptor out of a temporary.
    static_assert(std::is_same<decltype(spi::TransferDesc{}.setLineWidths(spi::LaneWidth::Dual, spi::LaneWidth::Quad,
                                                                          spi::LaneWidth::Single)),
                               spi::TransferDesc>::value,
                  "rvalue form must return by value");
    static_assert(
        std::is_same<decltype(spi::TransferDesc{}.setLineWidths(spi::PhaseWidths{})), spi::TransferDesc>::value,
        "rvalue PhaseWidths form must return by value");
    auto moved = spi::TransferDesc{}.setLineWidths(spi::LaneWidth::Dual, spi::LaneWidth::Quad, spi::LaneWidth::Single);
    EXPECT_TRUE(moved.override_line_widths);
    EXPECT_EQ(moved.line_widths.command, spi::LaneWidth::Dual);
    EXPECT_EQ(moved.line_widths.address, spi::LaneWidth::Quad);

    spi::TransferDesc desc;
    static_assert(std::is_same<decltype(desc.setLineWidths(spi::PhaseWidths{})), spi::TransferDesc&>::value,
                  "lvalue form must return a reference");
    static_assert(std::is_same<decltype(desc.setLineWidths(spi::LaneWidth::Single, spi::LaneWidth::Single,
                                                           spi::LaneWidth::Single)),
                               spi::TransferDesc&>::value,
                  "lvalue lane form must return a reference");
    auto& ref = desc.setLineWidths(spi::PhaseWidths{});
    EXPECT_EQ(&ref, &desc);
    EXPECT_TRUE(desc.override_line_widths);
}

TEST(MasterAccessor, NullSharedBusConstructionDoesNotDereferenceBus)
{
    std::shared_ptr<spi::IBus> no_bus;
    spi::MasterAccessConfig cfg{};
    cfg.pin_cs = 5;
    // Constructing (and destroying) the accessor must not touch the bus.
    spi::MasterAccessor accessor{no_bus, cfg};
    EXPECT_FALSE(accessor.inAccess());
}

TEST(MasterAccessor, TransferWrapsTransaction)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.pin_cs = 5;
    spi::MasterAccessor accessor{bus, cfg};

    const uint8_t tx[] = {0x12};
    auto result        = accessor.write(data::ConstDataSpan{tx, sizeof(tx)});

    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(bus.calls.size(), 1u);
    EXPECT_EQ(bus.begin_transaction_count, 1u);
    EXPECT_EQ(bus.end_transaction_count, 1u);
    ASSERT_EQ(bus.transaction_owners.size(), 2u);
    EXPECT_EQ(bus.transaction_owners[0], &accessor);
    EXPECT_EQ(bus.transaction_owners[1], &accessor);
    EXPECT_EQ(bus.transaction_cfgs[0].pin_cs, 5);
}

TEST(MasterAccessor, CoreTransferRequiresOpenTransaction)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessor accessor{bus, spi::MasterAccessConfig{}};
    auto result = accessor.transfer(spi::TransferDesc{}, data::ConstDataSpan{}, data::DataSpan{});

    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), error::error_t::INVALID_STATE);
    EXPECT_TRUE(bus.calls.empty());
}

TEST(MasterAccessor, ExplicitAccessSpansBorrowedTransfers)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessor accessor{bus, spi::MasterAccessConfig{}};

    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    const uint8_t first[]  = {0x12};
    const uint8_t second[] = {0x34};
    auto first_result      = accessor.write(data::ConstDataSpan{first, sizeof(first)});
    auto second_result     = accessor.write(data::ConstDataSpan{second, sizeof(second)});
    ASSERT_TRUE(first_result.has_value());
    ASSERT_TRUE(second_result.has_value());
    EXPECT_EQ(*first_result, sizeof(first));
    EXPECT_EQ(*second_result, sizeof(second));
    EXPECT_TRUE(accessor.endAccess().has_value());

    ASSERT_EQ(bus.calls.size(), 2u);
    EXPECT_EQ(bus.begin_transaction_count, 1u);
    EXPECT_EQ(bus.end_transaction_count, 1u);
}

TEST(MasterAccessor, NestedAccessIsRejectedWithoutChangingPhysicalScope)
{
    StubIBus bus;
    spi::MasterAccessor accessor{bus, spi::MasterAccessConfig{}};

    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    auto nested = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_FALSE(nested.has_value());
    EXPECT_EQ(nested.error(), error::error_t::INVALID_STATE);
    EXPECT_EQ(bus.begin_transaction_count, 1u);
    EXPECT_TRUE(accessor.inAccess());
    EXPECT_TRUE(accessor.endAccess().has_value());
    EXPECT_EQ(bus.end_transaction_count, 1u);
}

TEST(MasterAccessor, WaitFailureIsPerIoAndLaterTransferCanContinue)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessor accessor{bus, spi::MasterAccessConfig{}};
    const uint8_t byte[] = {0x12};
    const data::ConstDataSpan tx{byte, sizeof(byte)};

    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    bus.fail_wait = true;
    auto failed   = accessor.transfer(spi::TransferDesc{}, tx, data::DataSpan{});
    ASSERT_FALSE(failed.has_value());
    EXPECT_EQ(failed.error(), error::error_t::IO_ERROR);
    ASSERT_EQ(bus.calls.size(), 1u);
    auto failed_status = accessor.getLastTransferStatus();
    ASSERT_TRUE(failed_status.has_value());
    EXPECT_EQ(failed_status->error, error::error_t::IO_ERROR);
    EXPECT_EQ(failed_status->completion, bus::CompletionLevel::Aborted);

    bus.fail_wait = false;
    auto next     = accessor.transfer(spi::TransferDesc{}, tx, data::DataSpan{});
    ASSERT_TRUE(next.has_value());
    EXPECT_EQ(next->tx, sizeof(byte));
    EXPECT_EQ(bus.calls.size(), 2u);
    auto status = accessor.getLastTransferStatus();
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->totals.tx, sizeof(byte));
    EXPECT_EQ(status->error, error::error_t::OK);
    EXPECT_EQ(status->completion, bus::CompletionLevel::Complete);
    EXPECT_TRUE(accessor.endAccess().has_value());
}

TEST(MasterAccessor, PreflightRejectionIsPerIoAndLaterTransferCanContinue)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessor accessor{bus, spi::MasterAccessConfig{}};
    const uint8_t byte[] = {0x12};
    const data::ConstDataSpan tx{byte, sizeof(byte)};

    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    bus.fail_transfer = true;
    auto first        = accessor.transfer(spi::TransferDesc{}, tx, data::DataSpan{});
    ASSERT_FALSE(first.has_value());
    EXPECT_EQ(first.error(), error::error_t::IO_ERROR);
    EXPECT_TRUE(bus.calls.empty());

    bus.fail_transfer = false;
    auto second       = accessor.transfer(spi::TransferDesc{}, tx, data::DataSpan{});
    ASSERT_TRUE(second.has_value());
    EXPECT_EQ(second->tx, sizeof(byte));
    EXPECT_EQ(bus.calls.size(), 1u);
    EXPECT_TRUE(accessor.endAccess().has_value());
}

TEST(MasterAccessor, WriteCommandDataSplitsDcLevel)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.command_bits = 8;
    spi::MasterAccessor accessor{bus, cfg};

    const uint8_t tx[] = {0x2A, 0x00, 0xEF};
    auto result        = accessor.writeCommandData(data::ConstDataSpan{tx, sizeof(tx)});

    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(bus.calls.size(), 1u);
    EXPECT_TRUE(bus.calls[0].desc.dc_level_valid);
    EXPECT_TRUE(bus.calls[0].desc.dc_level);
    EXPECT_EQ(bus.calls[0].desc.command, 0x2Au);
    EXPECT_EQ(bus.calls[0].desc.command_bytes, 1u);
    EXPECT_EQ(bus.calls[0].desc.command_dc_level, 0);
    EXPECT_EQ(bus.calls[0].desc.data_dc_level, 1);
    EXPECT_EQ(bus.calls[0].tx, (std::vector<uint8_t>{0x00, 0xEF}));
}

TEST(MasterAccessor, WriteCommandDataCanTakeSeparateCommand)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.command_bits = 8;
    spi::MasterAccessor accessor{bus, cfg};

    const uint8_t tx[] = {0x11, 0x22};
    auto result        = accessor.writeCommandData(0x2C, data::ConstDataSpan{tx, sizeof(tx)});

    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(bus.calls.size(), 1u);
    EXPECT_EQ(bus.calls[0].desc.command, 0x2Cu);
    EXPECT_EQ(bus.calls[0].desc.command_bytes, 1u);
    EXPECT_EQ(bus.calls[0].tx, (std::vector<uint8_t>{0x11, 0x22}));
}

TEST(MasterAccessor, WriteCommandDataSourceLimitsTransferLength)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.command_bits = 8;
    spi::MasterAccessor accessor{bus, cfg};

    const uint8_t bytes[] = {0xA0, 0xA1, 0xA2, 0xA3};
    data::MemorySource src{data::ConstDataSpan{bytes, sizeof(bytes)}};
    auto result = accessor.writeCommandData(0x2C, src, 2);

    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(bus.calls.size(), 1u);
    EXPECT_EQ(bus.calls[0].desc.command, 0x2Cu);
    EXPECT_EQ(bus.calls[0].desc.command_bytes, 1u);
    EXPECT_EQ(bus.calls[0].tx, (std::vector<uint8_t>{0xA0, 0xA1}));
}

TEST(MasterAccessor, WriteCommandDataUsesWriteDummyCycle)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.command_bits       = 8;
    cfg.read_dummy_cycles  = 9;
    cfg.write_dummy_cycles = 4;
    spi::MasterAccessor accessor{bus, cfg};

    const uint8_t tx[] = {0x01};
    auto result        = accessor.writeCommandData(0x2C, data::ConstDataSpan{tx, sizeof(tx)});

    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(bus.calls.size(), 1u);
    EXPECT_EQ(bus.calls[0].desc.dummy_cycles, 4u);
}

TEST(MasterAccessor, ReadCommandDataUsesReadDummyCycle)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.command_bits       = 8;
    cfg.read_dummy_cycles  = 8;
    cfg.write_dummy_cycles = 4;
    spi::MasterAccessor accessor{bus, cfg};

    uint8_t rx[1] = {};
    auto result   = accessor.readCommandData(0x0B, data::DataSpan{rx, sizeof(rx)});

    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(bus.calls.size(), 1u);
    EXPECT_EQ(bus.calls[0].desc.dummy_cycles, 8u);
}

TEST(MasterAccessor, WriteCommandAddressDataBuildsSingleTransfer)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.command_bits       = 8;
    cfg.address_bits       = 24;
    cfg.read_dummy_cycles  = 9;
    cfg.write_dummy_cycles = 4;
    spi::MasterAccessor accessor{bus, cfg};

    const uint8_t tx[] = {0xDE, 0xAD};
    auto result        = accessor.writeCommandAddressData(0x02, 0x00123456, data::ConstDataSpan{tx, sizeof(tx)});

    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(bus.calls.size(), 1u);
    EXPECT_EQ(bus.calls[0].desc.command, 0x02u);
    EXPECT_EQ(bus.calls[0].desc.command_bytes, 1u);
    EXPECT_EQ(bus.calls[0].desc.address, 0x00123456u);
    EXPECT_EQ(bus.calls[0].desc.address_bytes, 3u);
    EXPECT_EQ(bus.calls[0].desc.dummy_cycles, 4u);
    EXPECT_EQ(bus.calls[0].desc.command_dc_level, 0);
    EXPECT_EQ(bus.calls[0].desc.address_dc_level, 1);
    EXPECT_EQ(bus.calls[0].desc.data_dc_level, 1);
    EXPECT_EQ(bus.calls[0].tx, (std::vector<uint8_t>{0xDE, 0xAD}));
}

TEST(MasterAccessor, WriteCommandAddressDataSourceLimitsTransferLength)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.command_bits       = 8;
    cfg.address_bits       = 24;
    cfg.read_dummy_cycles  = 9;
    cfg.write_dummy_cycles = 4;
    spi::MasterAccessor accessor{bus, cfg};

    const uint8_t tx[] = {0xA0, 0xA1, 0xA2};
    data::MemorySource src{data::ConstDataSpan{tx, sizeof(tx)}};
    auto result = accessor.writeCommandAddressData(0x02, 0x00123456, src, 2);

    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(bus.calls.size(), 1u);
    EXPECT_EQ(bus.calls[0].desc.command, 0x02u);
    EXPECT_EQ(bus.calls[0].desc.command_bytes, 1u);
    EXPECT_EQ(bus.calls[0].desc.address, 0x00123456u);
    EXPECT_EQ(bus.calls[0].desc.address_bytes, 3u);
    EXPECT_EQ(bus.calls[0].desc.dummy_cycles, 4u);
    EXPECT_EQ(bus.calls[0].desc.data_dc_level, 1);
    EXPECT_EQ(bus.calls[0].tx, (std::vector<uint8_t>{0xA0, 0xA1}));
}

TEST(MasterAccessor, ReadCommandAddressDataBuildsSingleTransfer)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.command_bits       = 8;
    cfg.address_bits       = 16;
    cfg.read_dummy_cycles  = 8;
    cfg.write_dummy_cycles = 4;
    spi::MasterAccessor accessor{bus, cfg};

    uint8_t rx[3] = {};
    auto result   = accessor.readCommandAddressData(0x0B, 0x1234, data::DataSpan{rx, sizeof(rx)});

    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result.value(), 3u);
    EXPECT_EQ((std::vector<uint8_t>{rx, rx + sizeof(rx)}), (std::vector<uint8_t>{0x40, 0x41, 0x42}));
    ASSERT_EQ(bus.calls.size(), 1u);
    EXPECT_EQ(bus.calls[0].desc.command, 0x0Bu);
    EXPECT_EQ(bus.calls[0].desc.command_bytes, 1u);
    EXPECT_EQ(bus.calls[0].desc.address, 0x1234u);
    EXPECT_EQ(bus.calls[0].desc.address_bytes, 2u);
    EXPECT_EQ(bus.calls[0].desc.dummy_cycles, 8u);
    EXPECT_EQ(bus.calls[0].rx_len, 3u);
}

TEST(MasterAccessor, SendDummyClockUsesTransferDesc)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessor accessor{bus, spi::MasterAccessConfig{}};
    auto result = accessor.sendDummyClock(12);

    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(bus.calls.size(), 1u);
    EXPECT_EQ(bus.calls[0].desc.dummy_cycles, 12);
    EXPECT_TRUE(bus.calls[0].tx.empty());
    EXPECT_EQ(bus.calls[0].rx_len, 0u);
}

// Regression: writeCommandData(span) must reject command_bits == 0
// rather than silently degrading to write(). Setting a command length is
// mandatory for the command-sugar family; callers that want a plain write
// must call write() directly.
TEST(MasterAccessor, WriteCommandDataSpanRejectsZeroCommandLength)
{
    StubIBus bus;
    ASSERT_TRUE(bus.init(spi::IBusConfig{}).has_value());

    spi::MasterAccessConfig cfg{};
    // command_bits defaults to 0 — no command configured.
    spi::MasterAccessor accessor{bus, cfg};

    const uint8_t tx[] = {0xDE, 0xAD};
    auto result        = accessor.writeCommandData(data::ConstDataSpan{tx, sizeof(tx)});

    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), error::error_t::INVALID_ARGUMENT);
    // Nothing must have been sent to the bus.
    EXPECT_TRUE(bus.calls.empty());
}

TEST(IBus, DefaultTransferReturnsUnsupported)
{
    spi::IBus bus;
    spi::MasterAccessConfig cfg{};
    spi::MasterAccessor accessor{bus, cfg};
    spi::TransferDesc desc;
    auto begun = accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << "err=" << error::toString(begun.error());
    auto result = accessor.transfer(desc, data::ConstDataSpan{}, data::DataSpan{});

    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), error::error_t::UNSUPPORTED);
    auto ended = accessor.endAccess();
    ASSERT_EQ(lhal_test_support::resultOperation(ended), error::error_t::OK)
        << "err=" << error::toString(lhal_test_support::resultOperation(ended));
}

// ---- ScopedAccess (operation + CS scope RAII) ---------------------------

TEST(ScopedAccess, ClosesTheOperationOnScopeExit)
{
    StubIBus bus;
    spi::MasterAccessConfig cfg{};
    spi::MasterAccessor dev{bus, cfg};

    {
        bus::ScopedAccess scope{dev};
        ASSERT_TRUE(scope.has_value()) << lhal::v2::error::toString(scope.error());
        EXPECT_EQ(scope.error(), lhal::v2::error::error_t::OK);
        EXPECT_EQ(bus.begin_transaction_count, 1u);
        EXPECT_EQ(bus.end_transaction_count, 0u);
    }  // scope exit = endAccess, even on an early return
    EXPECT_EQ(bus.end_transaction_count, 1u);
}

TEST(ScopedAccess, SurfacesABeginFailureWithoutClosing)
{
    StubIBus bus;
    bus.fail_begin_transaction = true;
    spi::MasterAccessConfig cfg{};
    spi::MasterAccessor dev{bus, cfg};

    {
        bus::ScopedAccess scope{dev};
        EXPECT_FALSE(scope.has_value());
        EXPECT_EQ(scope.error(), lhal::v2::error::error_t::NOT_IMPLEMENTED);
    }
    EXPECT_EQ(bus.end_transaction_count, 0u);  // nothing to close
}

TEST(ScopedAccess, FinishReportsPhysicalEndFailureAndClosesAccess)
{
    StubIBus bus;
    spi::MasterAccessor dev{bus, spi::MasterAccessConfig{}};
    bus::ScopedAccess scope{dev, ::lhal::v2::bus::WaitFor::ms(0)};
    ASSERT_TRUE(scope.has_value()) << lhal::v2::error::toString(scope.error());
    bus.fail_end_operation = true;

    auto finished = scope.finish();
    ASSERT_FALSE(finished.has_value());
    EXPECT_EQ(lhal_test_support::resultError(finished), error::error_t::IO_ERROR);
    EXPECT_FALSE(scope.has_value());
    EXPECT_EQ(scope.error(), error::error_t::OK);
    EXPECT_FALSE(dev.inAccess());
    EXPECT_EQ(bus.end_transaction_count, 1u);
}

TEST(SoftwareIBus, WriteDrivesCsDcClockAndMosi)
{
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;

    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_dc   = softPin(1);
    bus_cfg.pin_mosi = softPin(2);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.pin_cs       = softPin(3);
    cfg.freq         = 20000000;
    cfg.command_bits = 8;
    cfg.dc_mode      = spi::DcMode::Pin;
    spi::MasterAccessor accessor{bus, cfg};
    port.clear();

    const uint8_t tx[] = {0xA5, 0x5A};
    auto result        = accessor.writeCommandData(data::ConstDataSpan{tx, sizeof(tx)});

    ASSERT_TRUE(result.has_value());
    EXPECT_GE(countWrites(port.events, softPin(0), true), 8u);
    EXPECT_GE(countWrites(port.events, softPin(0), false), 8u);
    EXPECT_GT(countWrites(port.events, softPin(2), true), 0u);
    EXPECT_GT(countWrites(port.events, softPin(2), false), 0u);
    EXPECT_EQ(countWrites(port.events, softPin(1), false), 1u);
    EXPECT_EQ(countWrites(port.events, softPin(1), true), 1u);
    EXPECT_EQ(countWrites(port.events, softPin(3), false), 1u);
    EXPECT_EQ(countWrites(port.events, softPin(3), true), 1u);
}

TEST(SoftwareIBus, CapabilitiesFollowConfiguredDataPins)
{
    const auto clk  = softPin(0);
    const auto mosi = softPin(1);
    const auto miso = softPin(2);

    lhal::v2::spi::Bus_software shared_rx_bus;
    spi::BusConfig shared_rx_cfg;
    shared_rx_cfg.pin_clk  = clk;
    shared_rx_cfg.pin_mosi = mosi;
    ASSERT_TRUE(shared_rx_bus.init(shared_rx_cfg).has_value());
    auto shared = shared_rx_bus.capabilities();
    EXPECT_TRUE(shared.supports(bus::BusFeature::MasterTransfer));
    EXPECT_TRUE(shared.supports(bus::BusFeature::Transmit));
    EXPECT_TRUE(shared.supports(bus::BusFeature::Receive));
    EXPECT_FALSE(shared.supports(bus::BusFeature::FullDuplex));
    EXPECT_TRUE(shared.supports(bus::BusFeature::MosiSharedRx));

    lhal::v2::spi::Bus_software full_duplex_bus;
    spi::BusConfig full_duplex_cfg;
    full_duplex_cfg.pin_clk  = clk;
    full_duplex_cfg.pin_mosi = mosi;
    full_duplex_cfg.pin_miso = miso;
    ASSERT_TRUE(full_duplex_bus.init(full_duplex_cfg).has_value());
    auto full = full_duplex_bus.capabilities();
    EXPECT_TRUE(full.supports(bus::BusFeature::Transmit));
    EXPECT_TRUE(full.supports(bus::BusFeature::Receive));
    EXPECT_TRUE(full.supports(bus::BusFeature::FullDuplex));
    // HalfDuplexSharedMosi is a per-device choice, so wiring MISO does not withdraw it.
    EXPECT_TRUE(full.supports(bus::BusFeature::MosiSharedRx));

    lhal::v2::spi::Bus_software receive_only_bus;
    spi::BusConfig receive_only_cfg;
    receive_only_cfg.pin_clk  = clk;
    receive_only_cfg.pin_miso = miso;
    ASSERT_TRUE(receive_only_bus.init(receive_only_cfg).has_value());
    auto receive_only = receive_only_bus.capabilities();
    EXPECT_FALSE(receive_only.supports(bus::BusFeature::Transmit));
    EXPECT_TRUE(receive_only.supports(bus::BusFeature::Receive));
    EXPECT_FALSE(receive_only.supports(bus::BusFeature::FullDuplex));
    EXPECT_FALSE(receive_only.supports(bus::BusFeature::MosiSharedRx));
}

// Per-device D/C override: a non-negative MasterAccessConfig::pin_dc
// beats the bus-level pin_dc — the bus-level pin must stay untouched.
TEST(SoftwareIBus, AccessorPinDcOverridesBusPinDc)
{
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;

    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_dc   = softPin(1);  // bus-level default D/C
    bus_cfg.pin_mosi = softPin(2);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());
    port.clear();

    spi::MasterAccessConfig cfg{};
    cfg.pin_cs       = softPin(3);
    cfg.pin_dc       = softPin(4);  // device-level override
    cfg.dc_mode      = spi::DcMode::Pin;
    cfg.freq         = 20000000;
    cfg.command_bits = 8;
    spi::MasterAccessor accessor{bus, cfg};

    const uint8_t tx[] = {0xA5, 0x5A};
    auto result        = accessor.writeCommandData(data::ConstDataSpan{tx, sizeof(tx)});

    ASSERT_TRUE(result.has_value());
    // The override pin carries the command/data D/C swing...
    EXPECT_EQ(countWrites(port.events, softPin(4), false), 1u);
    EXPECT_GE(countWrites(port.events, softPin(4), true), 1u);
    // ...and the bus-level D/C pin stays silent.
    EXPECT_EQ(countWrites(port.events, softPin(1), false), 0u);
    EXPECT_EQ(countWrites(port.events, softPin(1), true), 0u);
}

// Rejection boundary for the single-lane software variant: multi-lane
// modes remain unimplemented, while half-duplex TX and RX are sequential.
TEST(SoftwareIBus, UnimplementedDataModesAreRejected)
{
    auto& gpio = softwareSpiGPIO();
    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_miso = softPin(1);
    bus_cfg.pin_mosi = softPin(2);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());
    gpio._port.clear();

    const uint8_t tx[] = {0x01};
    uint8_t rx[1]      = {};

    // Multi-lane: rejected even for a one-directional write.
    {
        spi::MasterAccessConfig cfg{};
        cfg.freq      = 20000000;
        cfg.data_path = spi::DataPath::HalfDuplex;
        cfg.setLineWidths(spi::LaneWidth::Single, spi::LaneWidth::Single, spi::LaneWidth::Quad);
        spi::MasterAccessor accessor{bus, cfg};
        auto result = accessor.write(data::ConstDataSpan{tx, sizeof(tx)});
        ASSERT_FALSE(result.has_value());
        EXPECT_EQ(result.error(), error::error_t::UNSUPPORTED);
    }

    // In-band D/C bit: a valid shape this variant does not drive yet.
    {
        auto cfg = spi::MasterAccessConfig{}.setupWithDcBit().setFreq(20000000);
        spi::MasterAccessor accessor{bus, cfg};
        auto result = accessor.write(data::ConstDataSpan{tx, sizeof(tx)});
        ASSERT_FALSE(result.has_value());
        EXPECT_EQ(result.error(), error::error_t::UNSUPPORTED);
    }

    // Half-duplex carrying both tx and rx data: TX then RX.
    {
        gpio._port.setReadValue(true);
        spi::MasterAccessConfig cfg{};
        cfg.freq      = 20000000;
        cfg.data_path = spi::DataPath::HalfDuplex;
        spi::MasterAccessor accessor{bus, cfg};
        ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
        auto result =
            accessor.transfer(spi::TransferDesc{}, data::ConstDataSpan{tx, sizeof(tx)}, data::DataSpan{rx, sizeof(rx)});
        auto end = accessor.endAccess();
        ASSERT_TRUE(result.has_value()) << "err=" << error::toString(result.error());
        ASSERT_TRUE(end.has_value()) << "err=" << error::toString(lhal_test_support::resultOperation(end));
        EXPECT_EQ(rx[0], 0xFF);
    }

    // Half-duplex one-directional write: still works.
    {
        spi::MasterAccessConfig cfg{};
        cfg.freq      = 20000000;
        cfg.data_path = spi::DataPath::HalfDuplex;
        spi::MasterAccessor accessor{bus, cfg};
        auto result = accessor.write(data::ConstDataSpan{tx, sizeof(tx)});
        EXPECT_TRUE(result.has_value());
    }
}

TEST(SoftwareIBus, MisoLessReadRequiresAndUsesSharedMosi)
{
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;
    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_mosi = softPin(2);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());

    uint8_t rx[1]      = {};
    const uint8_t tx[] = {0xA5};

    spi::MasterAccessConfig full_cfg{};
    full_cfg.freq = 20000000;
    spi::MasterAccessor full{bus, full_cfg};
    ASSERT_TRUE(full.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    port.clear();
    auto rejected =
        full.transfer(spi::TransferDesc{}, data::ConstDataSpan{tx, sizeof(tx)}, data::DataSpan{rx, sizeof(rx)});
    EXPECT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(countWrites(port.events, softPin(0), true), 0u);
    EXPECT_TRUE(full.endAccess().has_value());

    spi::MasterAccessConfig half_cfg{};
    half_cfg.freq      = 20000000;
    half_cfg.data_path = spi::DataPath::HalfDuplexSharedMosi;
    spi::MasterAccessor half{bus, half_cfg};
    port.setReadValue(true);
    ASSERT_TRUE(half.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    port.clear();
    auto transferred =
        half.transfer(spi::TransferDesc{}, data::ConstDataSpan{tx, sizeof(tx)}, data::DataSpan{rx, sizeof(rx)});
    ASSERT_TRUE(transferred.has_value()) << "err=" << error::toString(transferred.error());
    ASSERT_TRUE(half.endAccess().has_value());
    EXPECT_EQ(rx[0], 0xFF);

    const auto input_mode = std::find_if(port.events.begin(), port.events.end(), [](const auto& event) {
        return event.gpio_num == 2 && event.kind == RecordingPort::Kind::SetMode &&
               event.mode == types::gpio_mode_t::Input;
    });
    ASSERT_NE(input_mode, port.events.end());
    const auto output_mode = std::find_if(input_mode + 1, port.events.end(), [](const auto& event) {
        return event.gpio_num == 2 && event.kind == RecordingPort::Kind::SetMode &&
               event.mode == types::gpio_mode_t::Output;
    });
    ASSERT_NE(output_mode, port.events.end());
    EXPECT_TRUE(std::any_of(port.events.begin(), input_mode, [](const auto& event) {
        return event.gpio_num == 2 && event.kind == RecordingPort::Kind::Write;
    }));
    EXPECT_TRUE(std::any_of(input_mode, output_mode, [](const auto& event) {
        return event.gpio_num == 2 && event.kind == RecordingPort::Kind::Read;
    }));
}

TEST(SoftwareIBus, SharedMosiReceivesOnMosiEvenWhenTheBusWiresMiso)
{
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;
    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_miso = softPin(1);
    bus_cfg.pin_mosi = softPin(2);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.freq      = 20000000;
    cfg.data_path = spi::DataPath::HalfDuplexSharedMosi;
    spi::MasterAccessor accessor{bus, cfg};
    port.setReadValue(true);
    port.clear();
    uint8_t rx[1] = {};
    auto read     = accessor.read(rx, sizeof(rx));
    ASSERT_TRUE(read.has_value()) << "err=" << error::toString(read.error());
    EXPECT_EQ(rx[0], 0xFF);

    const auto mosi_input = std::any_of(port.events.begin(), port.events.end(), [](const auto& event) {
        return event.gpio_num == 2 && event.kind == RecordingPort::Kind::SetMode &&
               event.mode == types::gpio_mode_t::Input;
    });
    EXPECT_TRUE(mosi_input);
    const auto mosi_reads = std::count_if(port.events.begin(), port.events.end(), [](const auto& event) {
        return event.gpio_num == 2 && event.kind == RecordingPort::Kind::Read;
    });
    EXPECT_EQ(mosi_reads, 8);
    EXPECT_TRUE(std::none_of(port.events.begin(), port.events.end(), [](const auto& event) {
        return event.gpio_num == 1 && event.kind == RecordingPort::Kind::Read;
    }));
}

TEST(SoftwareIBus, PlainHalfDuplexDoesNotFallBackToMosiWithoutMiso)
{
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;
    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_mosi = softPin(2);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.freq      = 20000000;
    cfg.data_path = spi::DataPath::HalfDuplex;
    spi::MasterAccessor accessor{bus, cfg};
    port.clear();
    uint8_t rx[1] = {};
    auto read     = accessor.read(rx, sizeof(rx));
    ASSERT_FALSE(read.has_value());
    EXPECT_EQ(read.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(countWrites(port.events, softPin(0), true), 0u);
}

TEST(SoftwareIBus, DcModeNoneLeavesTheBusDcPinAlone)
{
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;
    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_dc   = softPin(1);
    bus_cfg.pin_mosi = softPin(2);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());

    // A device without D/C (DcMode::None, the default) shares the bus with a
    // display: its command/data split must not move the display's D/C line.
    spi::MasterAccessConfig cfg{};
    cfg.pin_cs       = softPin(3);
    cfg.freq         = 20000000;
    cfg.command_bits = 8;
    spi::MasterAccessor accessor{bus, cfg};
    port.clear();
    const uint8_t tx[] = {0xA5, 0x5A};
    auto result        = accessor.writeCommandData(data::ConstDataSpan{tx, sizeof(tx)});
    ASSERT_TRUE(result.has_value()) << "err=" << error::toString(result.error());
    EXPECT_GT(countWrites(port.events, softPin(0), true), 0u);
    EXPECT_EQ(countWrites(port.events, softPin(1), false), 0u);
    EXPECT_EQ(countWrites(port.events, softPin(1), true), 0u);
}

TEST(SoftwareIBus, DcModePinWithoutAnyDcPinIsUnsupportedBeforeClocking)
{
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;
    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_mosi = softPin(2);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.freq         = 20000000;
    cfg.command_bits = 8;
    cfg.dc_mode      = spi::DcMode::Pin;
    spi::MasterAccessor accessor{bus, cfg};
    port.clear();
    const uint8_t tx[] = {0xA5};
    auto result        = accessor.writeCommandData(data::ConstDataSpan{tx, sizeof(tx)});
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error(), error::error_t::UNSUPPORTED);
    EXPECT_EQ(countWrites(port.events, softPin(0), true), 0u);
}

TEST(SoftwareIBus, ReadSamplesMiso)
{
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;

    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_miso = softPin(4);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());
    port.clear();
    port.setReadValue(true);

    spi::MasterAccessConfig cfg{};
    cfg.freq = 20000000;
    spi::MasterAccessor accessor{bus, cfg};

    uint8_t rx[1] = {};
    auto result   = accessor.read(rx, sizeof(rx));

    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result.value(), sizeof(rx));
    EXPECT_EQ(rx[0], 0xFF);
    EXPECT_EQ(countWrites(port.events, softPin(0), true), 8u);
    EXPECT_GE(countWrites(port.events, softPin(0), false), 8u);
}

TEST(SpiConfig, TemporaryPresetAndSetterChainCanBindToConstReference)
{
    const auto& cfg = spi::MasterAccessConfig{}.setupWithPinDc(5).setPinCs(12).setCommandBits(16);
    EXPECT_EQ(cfg.pin_dc, 5);
    EXPECT_EQ(cfg.pin_cs, 12);
    EXPECT_EQ(cfg.command_bits, 16u);

    spi::MasterAccessConfig stored;
    EXPECT_EQ(&stored.setupWithDcBit().setFreq(20000000), &stored);
    EXPECT_EQ(stored.freq, 20000000u);
}

TEST(SoftwareIBus, ClockOnlyRejectsDataCommandAndAddressBeforeClocking)
{
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;
    spi::Bus_software bus;
    ASSERT_TRUE(bus.init(spi::BusConfig{}.setPinClk(softPin(0))).has_value());

    spi::MasterAccessor accessor{bus, spi::MasterAccessConfig{}.setFreq(20000000)};
    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    port.clear();

    const uint8_t tx[] = {0xA5};
    spi::TransferDesc command{};
    command.command_bytes = 1;
    spi::TransferDesc address{};
    address.address_bytes = 1;
    for (const auto& result : {accessor.transfer({}, {tx, sizeof(tx)}, {}), accessor.transfer(command, {}, {}),
                               accessor.transfer(address, {}, {})}) {
        ASSERT_FALSE(result.has_value());
        EXPECT_EQ(result.error(), error::error_t::UNSUPPORTED);
    }
    EXPECT_EQ(countWrites(port.events, softPin(0), true), 0u);
    EXPECT_TRUE(accessor.endAccess().has_value());
}

TEST(SoftwareIBus, DummyClockCountIsCycleCount)
{
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;

    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk = softPin(0);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());
    port.clear();

    spi::MasterAccessConfig cfg{};
    cfg.freq = 20000000;
    spi::MasterAccessor accessor{bus, cfg};

    auto result = accessor.sendDummyClock(16);

    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(countWrites(port.events, softPin(0), true), 16u);
    EXPECT_GE(countWrites(port.events, softPin(0), false), 16u);
}

TEST(SoftwareIBus, CommandAddressDataClockCountMatchesWireContract)
{
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;

    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_dc   = softPin(1);
    bus_cfg.pin_mosi = softPin(2);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.pin_cs             = softPin(3);
    cfg.freq               = 20000000;
    cfg.command_bits       = 8;
    cfg.address_bits       = 24;
    cfg.write_dummy_cycles = 4;
    spi::MasterAccessor accessor{bus, cfg};
    port.clear();

    const uint8_t tx[] = {0xDE, 0xAD};
    auto result        = accessor.writeCommandAddressData(0x02, 0x001234, data::ConstDataSpan{tx, sizeof(tx)});

    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(countWrites(port.events, softPin(0), true), 52u);
    EXPECT_GE(countWrites(port.events, softPin(0), false), 52u);
    EXPECT_EQ(countWrites(port.events, softPin(3), false), 1u);
    EXPECT_EQ(countWrites(port.events, softPin(3), true), 1u);
}

TEST(SoftwareIBus, LowLevelTransferHonorsCommandAddressDummyPhases)
{
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;

    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_dc   = softPin(1);
    bus_cfg.pin_mosi = softPin(2);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.pin_cs = softPin(3);
    cfg.freq   = 20000000;

    spi::MasterAccessor accessor{bus, cfg};
    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    port.clear();

    spi::TransferDesc desc;
    desc.command          = 0x02;
    desc.address          = 0x001234;
    desc.command_bytes    = 1;
    desc.address_bytes    = 3;
    desc.dummy_cycles     = 4;
    desc.command_dc_level = 0;
    desc.address_dc_level = 1;
    desc.data_dc_level    = 1;
    const uint8_t tx[]    = {0xDE, 0xAD};

    auto totals = accessor.transfer(desc, data::ConstDataSpan{tx, sizeof(tx)}, data::DataSpan{});
    ASSERT_TRUE(accessor.endAccess().has_value());

    ASSERT_TRUE(totals.has_value());
    EXPECT_EQ(totals->tx, sizeof(tx));
    EXPECT_EQ(totals->rx, size_t{0});
    EXPECT_EQ(countWrites(port.events, softPin(0), true), 52u);
    EXPECT_GE(countWrites(port.events, softPin(0), false), 52u);
}

TEST(SoftwareIBus, CpolHighIsAppliedBeforeCsAssert)
{
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;

    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_mosi = softPin(2);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());
    port.clear();

    spi::MasterAccessConfig cfg{};
    cfg.pin_cs   = softPin(3);
    cfg.freq     = 20000000;
    cfg.spi_mode = spi::Mode::Mode2;  // CPOL=1, CPHA=0
    spi::MasterAccessor accessor{bus, cfg};

    const uint8_t tx[] = {0x00};
    auto result        = accessor.write(data::ConstDataSpan{tx, sizeof(tx)});

    ASSERT_TRUE(result.has_value());
    ASSERT_LT(firstWriteIndex(port.events, softPin(0), true), port.events.size());
    ASSERT_LT(firstWriteIndex(port.events, softPin(3), false), port.events.size());
    EXPECT_LT(firstWriteIndex(port.events, softPin(0), true), firstWriteIndex(port.events, softPin(3), false));
}

TEST(SoftwareIBus, ExplicitAccessKeepsCsAssertedAcrossTransfers)
{
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;

    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_mosi = softPin(2);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.pin_cs = softPin(3);
    cfg.freq   = 20000000;
    spi::MasterAccessor accessor{bus, cfg};
    port.clear();

    const uint8_t first[]  = {0x12};
    const uint8_t second[] = {0x34};

    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    EXPECT_TRUE(accessor.write(data::ConstDataSpan{first, sizeof(first)}).has_value());
    EXPECT_TRUE(accessor.write(data::ConstDataSpan{second, sizeof(second)}).has_value());
    ASSERT_TRUE(accessor.endAccess().has_value());

    EXPECT_EQ(countWrites(port.events, softPin(3), false), 1u);
    EXPECT_EQ(countWrites(port.events, softPin(3), true), 1u);
}

TEST(SoftwareIBus, CoreTransferWaitsForItsOwnServiceCompletion)
{
    ScopedServiceRunnerClear clear_services;
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;

    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_mosi = softPin(2);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());
    port.clear();

    spi::MasterAccessConfig cfg{};
    cfg.freq = 1000000;
    spi::MasterAccessor accessor{bus, cfg};

    const uint8_t tx[] = {0x12, 0x34};
    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    auto started = accessor.transfer(spi::TransferDesc{}, data::ConstDataSpan{tx, sizeof(tx)}, data::DataSpan{});
    ASSERT_TRUE(started.has_value());
    EXPECT_FALSE(accessor.transferBusy());
    EXPECT_EQ(lhal::v2::Lovyan_Hal.Services.size(), 0u);
    EXPECT_EQ(started->tx, sizeof(tx));
    EXPECT_EQ(started->rx, size_t{0});
    EXPECT_TRUE(accessor.endAccess().has_value());
    EXPECT_GE(countWrites(port.events, softPin(0), true), sizeof(tx) * 8u);
}

TEST(SoftwareIBus, CoreTransferErrorPublishesOnceAndUnregistersService)
{
    ScopedServiceRunnerClear clear_services;
    auto& gpio = softwareSpiGPIO();

    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_mosi = softPin(2);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.freq = 1000000;
    spi::MasterAccessor accessor{bus, cfg};
    FailingAdvanceSource source;

    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    auto transferred = accessor.transfer(spi::TransferDesc{}, &source, 1, nullptr, 0);
    ASSERT_FALSE(transferred.has_value());
    EXPECT_EQ(transferred.error(), error::error_t::IO_ERROR);
    EXPECT_FALSE(accessor.transferBusy());
    EXPECT_EQ(lhal::v2::Lovyan_Hal.Services.size(), 0u);
    EXPECT_TRUE(accessor.endAccess().has_value());
}

TEST(SoftwareIBus, CoreTransferFailsWhenServiceRunnerIsFull)
{
    ScopedServiceRunnerClear clear_services;
    auto fillers = fillGlobalServiceRunner();

    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_mosi = softPin(2);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());

    spi::MasterAccessConfig cfg{};
    cfg.freq = 1000000;
    spi::MasterAccessor accessor{bus, cfg};

    const uint8_t tx[] = {0x12, 0x34};
    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    auto started = accessor.transfer(spi::TransferDesc{}, data::ConstDataSpan{tx, sizeof(tx)}, data::DataSpan{});
    ASSERT_FALSE(started.has_value());
    EXPECT_EQ(started.error(), error::error_t::OUT_OF_RESOURCE);
    EXPECT_FALSE(accessor.transferBusy());

    auto ended = accessor.endAccess();
    ASSERT_TRUE(ended.has_value());
    EXPECT_EQ(lhal::v2::Lovyan_Hal.Services.size(), service::ServiceRunner::kMaxServices);
    (void)fillers;
}

TEST(SoftwareIBus, ConsecutiveCoreTransfersReturnIndividualTotals)
{
    ScopedServiceRunnerClear clear_services;
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;

    lhal::v2::spi::Bus_software bus;
    spi::BusConfig bus_cfg;
    bus_cfg.pin_clk  = softPin(0);
    bus_cfg.pin_mosi = softPin(2);
    ASSERT_TRUE(bus.init(bus_cfg).has_value());
    port.clear();

    spi::MasterAccessConfig cfg{};
    cfg.freq = 1000000;
    spi::MasterAccessor accessor{bus, cfg};

    const uint8_t first[]  = {0x12, 0x34};
    const uint8_t second[] = {0x56};

    ASSERT_TRUE(accessor.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    auto first_totals =
        accessor.transfer(spi::TransferDesc{}, data::ConstDataSpan{first, sizeof(first)}, data::DataSpan{});
    auto second_totals =
        accessor.transfer(spi::TransferDesc{}, data::ConstDataSpan{second, sizeof(second)}, data::DataSpan{});
    ASSERT_TRUE(first_totals.has_value());
    ASSERT_TRUE(second_totals.has_value());
    EXPECT_EQ(first_totals->tx, sizeof(first));
    EXPECT_EQ(second_totals->tx, sizeof(second));
    EXPECT_TRUE(accessor.endAccess().has_value());
    EXPECT_EQ(lhal::v2::Lovyan_Hal.Services.size(), 0u);
}

TEST(SoftwareIBus, MultipleBusesCompleteIndependently)
{
    ScopedServiceRunnerClear clear_services;
    auto& gpio = softwareSpiGPIO();
    auto& port = gpio._port;

    lhal::v2::spi::Bus_software bus_a;
    spi::BusConfig cfg_a;
    cfg_a.pin_clk  = softPin(0);
    cfg_a.pin_mosi = softPin(2);
    ASSERT_TRUE(bus_a.init(cfg_a).has_value());

    lhal::v2::spi::Bus_software bus_b;
    spi::BusConfig cfg_b;
    cfg_b.pin_clk  = softPin(4);
    cfg_b.pin_mosi = softPin(5);
    ASSERT_TRUE(bus_b.init(cfg_b).has_value());
    port.clear();

    spi::MasterAccessConfig access_cfg{};
    access_cfg.freq = 1000000;
    spi::MasterAccessor accessor_a{bus_a, access_cfg};
    spi::MasterAccessor accessor_b{bus_b, access_cfg};

    const uint8_t tx_a[] = {0x12, 0x34};
    const uint8_t tx_b[] = {0x56, 0x78, 0x9a};

    ASSERT_TRUE(accessor_a.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    ASSERT_TRUE(accessor_b.beginAccess(::lhal::v2::bus::WaitFor::ms(0)).has_value());
    auto totals_a = accessor_a.transfer(spi::TransferDesc{}, data::ConstDataSpan{tx_a, sizeof(tx_a)}, data::DataSpan{});
    auto totals_b = accessor_b.transfer(spi::TransferDesc{}, data::ConstDataSpan{tx_b, sizeof(tx_b)}, data::DataSpan{});
    EXPECT_TRUE(accessor_a.endAccess().has_value());
    EXPECT_TRUE(accessor_b.endAccess().has_value());
    ASSERT_TRUE(totals_a.has_value());
    ASSERT_TRUE(totals_b.has_value());
    EXPECT_EQ(totals_a->tx, sizeof(tx_a));
    EXPECT_EQ(totals_b->tx, sizeof(tx_b));
    EXPECT_GE(countWrites(port.events, softPin(0), true), sizeof(tx_a) * 8u);
    EXPECT_GE(countWrites(port.events, softPin(4), true), sizeof(tx_b) * 8u);
}

TEST(SPIMasterAccessor, SetConfigRefreshesCachedCommandAndAddressBytes)
{
    StubIBus bus;
    spi::MasterAccessConfig cfg{};
    cfg.command_bits = 8;
    cfg.address_bits = 16;
    spi::MasterAccessor dev{bus, cfg};

    auto r1 = dev.writeCommandAddress(0x2au, 0x1234u);
    ASSERT_TRUE(r1.has_value()) << lhal::v2::error::toString(r1.error());
    ASSERT_EQ(bus.calls.size(), 1u);
    EXPECT_EQ(bus.calls.back().desc.command_bytes, 1u);
    EXPECT_EQ(bus.calls.back().desc.address_bytes, 2u);

    cfg.command_bits = 16;
    cfg.address_bits = 24;
    ASSERT_TRUE(dev.setConfig(cfg).has_value());
    auto r2 = dev.writeCommandAddress(0x2a01u, 0x123456u);
    ASSERT_TRUE(r2.has_value()) << lhal::v2::error::toString(r2.error());
    ASSERT_EQ(bus.calls.size(), 2u);
    EXPECT_EQ(bus.calls.back().desc.command_bytes, 2u);
    EXPECT_EQ(bus.calls.back().desc.address_bytes, 3u);

    cfg.command_bits = 0;
    ASSERT_TRUE(dev.setConfig(cfg).has_value());
    auto r3 = dev.writeCommand(0x2au);
    ASSERT_FALSE(r3.has_value());
    EXPECT_EQ(r3.error(), error::error_t::INVALID_ARGUMENT);

    cfg.command_bits = 40;
    ASSERT_TRUE(dev.setConfig(cfg).has_value());
    auto r4 = dev.writeCommand(0x2au);
    ASSERT_FALSE(r4.has_value());
    EXPECT_EQ(r4.error(), error::error_t::INVALID_ARGUMENT);
}

TEST(SPIMasterAccessor, SetConfigRefreshesCachedConfigValidity)
{
    StubIBus bus;
    const auto invalid_cfg = spi::MasterAccessConfig{}.setDcMode(static_cast<spi::DcMode>(3));
    const auto valid_cfg   = spi::MasterAccessConfig{};
    const auto wait        = ::lhal::v2::bus::WaitFor::ms(0);

    spi::MasterAccessor dev{bus, invalid_cfg};
    auto r1 = dev.beginAccess(wait);
    ASSERT_FALSE(r1.has_value());
    EXPECT_EQ(r1.error(), error::error_t::INVALID_ARGUMENT);

    ASSERT_TRUE(dev.setConfig(valid_cfg).has_value());
    auto r2 = dev.beginAccess(wait);
    ASSERT_TRUE(r2.has_value()) << lhal::v2::error::toString(r2.error());
    ASSERT_TRUE(dev.endAccess().has_value());

    auto rejected = dev.setConfig(invalid_cfg);
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), error::error_t::INVALID_ARGUMENT);
    auto r3 = dev.beginAccess(wait);
    ASSERT_TRUE(r3.has_value()) << lhal::v2::error::toString(r3.error());
    ASSERT_TRUE(dev.endAccess().has_value());
}

TEST(SPIMasterAccessor, RejectsNullNonEmptySpanWithoutCorruptingPending)
{
    StubIBus bus;
    spi::MasterAccessor dev{bus, spi::MasterAccessConfig{}};

    // Argument validation precedes Access-state check (same priority as UART Tx/RxAccessor).
    auto out_tx = dev.transfer({}, data::ConstDataSpan{nullptr, 4}, {});
    ASSERT_FALSE(out_tx.has_value());
    EXPECT_EQ(out_tx.error(), error::error_t::INVALID_ARGUMENT);

    auto out_rx = dev.transfer({}, {}, data::DataSpan{nullptr, 4});
    ASSERT_FALSE(out_rx.has_value());
    EXPECT_EQ(out_rx.error(), error::error_t::INVALID_ARGUMENT);

    auto out_sync = dev.write(data::ConstDataSpan{nullptr, 4});
    ASSERT_FALSE(out_sync.has_value());
    EXPECT_EQ(out_sync.error(), error::error_t::INVALID_ARGUMENT);

    auto cmd_cfg         = spi::MasterAccessConfig{};
    cmd_cfg.command_bits = 8;
    spi::MasterAccessor cmd_dev{bus, cmd_cfg};
    auto out_cmd = cmd_dev.writeCommandData(data::ConstDataSpan{nullptr, 4});
    ASSERT_FALSE(out_cmd.has_value());
    EXPECT_EQ(out_cmd.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_EQ(bus.begin_transaction_count, 0u);

    auto begun = dev.beginAccess(bus::WaitFor::ms(0));
    ASSERT_TRUE(begun.has_value()) << error::toString(begun.error());

    bus.busy           = true;
    const uint8_t tx[] = {0x12, 0x34};
    auto pending       = dev.transfer({}, {tx, sizeof(tx)}, {});
    ASSERT_TRUE(pending.has_value()) << error::toString(pending.error());
    EXPECT_TRUE(dev.transferBusy());

    auto bad_tx = dev.transfer({}, data::ConstDataSpan{nullptr, 4}, {});
    ASSERT_FALSE(bad_tx.has_value());
    EXPECT_EQ(bad_tx.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_TRUE(dev.transferBusy());

    auto bad_rx = dev.transfer({}, {}, data::DataSpan{nullptr, 4});
    ASSERT_FALSE(bad_rx.has_value());
    EXPECT_EQ(bad_rx.error(), error::error_t::INVALID_ARGUMENT);
    EXPECT_TRUE(dev.transferBusy());
    EXPECT_EQ(bus.calls.size(), 1u);

    bus.busy = false;
    ASSERT_TRUE(dev.endAccess().has_value());
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    lhal_test_support::installGtestWatchdog();
    lhal_test_support::beginDefaultHal();
    return RUN_ALL_TESTS();
}
