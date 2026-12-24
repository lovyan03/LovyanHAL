// SPDX-License-Identifier: MIT

#include "lhal/v2/hal/spi/spi.hpp"
#include "lhal/v2/hal/bus/global_registry.hpp"
#include "lhal/v2/hal/bus/transfer_drain.hpp"
#include "lhal/v2/hal/data/memory.hpp"
#include "lhal/v2/hal/error.hpp"

namespace lhal::v2::spi {

namespace {

void initIdlePin(IBus& bus, types::gpio_number_t pin)
{
    if (pin < 0 || !bus.managesLocalCsPin()) {
        return;
    }
    auto* gpio = bus.localResourceContext().gpio;
    if (gpio != nullptr) {
        auto p = gpio->tryGetPin(pin);
        if (p.has_value() && p->isValid() && p->setMode(types::gpio_mode_t::Output).has_value()) {
            p->writeHigh();
        }
    }
}

uint8_t transferBytesForBits(uint8_t bits)
{
    return (bits == 0) ? 0 : static_cast<uint8_t>((bits + 7u) >> 3);
}

uint32_t composeBigEndian(data::ConstDataSpan bytes)
{
    uint32_t value = 0;
    for (size_t i = 0; i < bytes.size && i < 4; ++i) {
        value = static_cast<uint32_t>((value << 8) | bytes.data[i]);
    }
    return value;
}

uint8_t validTransferBytes(uint8_t bits)
{
    const uint8_t bytes = transferBytesForBits(bits);
    return bytes <= 4 ? bytes : 0;
}

TransferDesc makeCommandDesc(uint8_t command_bytes, uint32_t command)
{
    TransferDesc desc;
    desc.dc_level_valid   = true;
    desc.dc_level         = true;
    desc.command          = command;
    desc.command_bytes    = command_bytes;
    desc.command_dc_level = 0;
    return desc;
}

TransferDesc makeCommandAddressDesc(uint8_t command_bytes, uint8_t address_bytes, uint32_t command, uint32_t address,
                                    uint8_t dummy_cycles)
{
    TransferDesc desc     = makeCommandDesc(command_bytes, command);
    desc.address          = address;
    desc.address_bytes    = address_bytes;
    desc.address_dc_level = 1;
    desc.dummy_cycles     = dummy_cycles;
    return desc;
}

// Records a join in the transfer status and passes its result on.
result_t<bus::TransferTotals> recordJoin(bus::TransferStatus& status, result_t<bus::TransferTotals> waited)
{
    if (!waited.has_value()) {
        status.totals.clear();
        status.error      = waited.error();
        status.completion = bus::CompletionLevel::Aborted;
        return lhal::v2::make_unexpected(waited.error());
    }
    status.totals     = waited.value();
    status.error      = error::error_t::OK;
    status.completion = bus::CompletionLevel::Complete;
    return waited.value();
}

}  // namespace

void MasterAccessor::updateConfigCache()
{
    _config_valid  = detail::validAccessConfig(_context.config);
    _command_bytes = validTransferBytes(_context.config.command_bits);
    _address_bytes = validTransferBytes(_context.config.address_bits);
}

MasterAccessor::MasterAccessor(IBus& bus, const MasterAccessConfig& access_config)
    : bus::IAccessor{bus}, _context{makeOperationContext(access_config)}
{
    updateConfigCache();
    initIdlePin(bus, access_config.pin_cs);
}

MasterAccessor::MasterAccessor(std::shared_ptr<IBus> bus, const MasterAccessConfig& access_config)
    : bus::IAccessor{std::move(bus)}, _context{makeOperationContext(access_config)}
{
    updateConfigCache();
    if (_bus != nullptr) {
        initIdlePin(getBus(), access_config.pin_cs);
    }
}

MasterAccessor::MasterAccessor(const BusHandle& bus, const MasterAccessConfig& access_config)
    : _context{makeOperationContext(access_config)}
{
    _handle = bus.token();
    updateConfigCache();
    initIdlePinThroughHandle();
}

MasterAccessor::~MasterAccessor()
{
    // Every binding (handle, reference, shared_ptr) holds the bus lock for
    // an open Access; ending it here keeps a destroyed accessor from
    // leaking the lock (and, for a handle, the registry gate entry). A
    // refused end (BUSY from this accessor's own callback) fences the bus
    // as broken instead of leaving it silently locked.
    if (_inOperationAccess()) {
        (void)endAccessInternal();
        if (_inOperationAccess()) {
            _markBusBrokenOnDestroy();
        }
    }
}

IBus& MasterAccessor::getBus(void) const
{
    return static_cast<IBus&>(*_bus);
}

result_t<void> MasterAccessor::bind(IBus& bus)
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
    // Configuration is valid before binding; initialize pins only once a bus
    // supplies their resource context, including when binding to a new bus.
    initIdlePin(bus, _context.config.pin_cs);
    return {};
}

result_t<void> MasterAccessor::bind(const BusHandle& bus)
{
    auto bound = _bindHandle(bus.token());
    if (bound.has_value()) {
        initIdlePinThroughHandle();
    }
    return bound;
}

result_t<void> MasterAccessor::unbind(void)
{
    return _unbindAny();
}

void MasterAccessor::initIdlePinThroughHandle(void)
{
    if (!_handleBound() || _inOperationAccess() || _bus != nullptr) {
        return;
    }
    if (_enterHandleGate(types::bus_kind_t::SPI, bus::BusRole::Master).has_value()) {
        HandleGateExit<> gate_exit{*this};
        initIdlePin(getBus(), _context.config.pin_cs);
    }
}

bool MasterAccessor::transferBusy(void)
{
    // A handle-bound accessor has no bus outside an Access.
    if (!_inOperationAccess() || _bus == nullptr) {
        return false;
    }
    if (_advancing_transfer) {
        return true;
    }
    // A terminal transfer can still leave descriptors for access cleanup.
    if (_last_transfer_status.completion != bus::CompletionLevel::Accepted) {
        return false;
    }
    detail::TransferProgressScope progress{_advancing_transfer};
    if (getBus().transferBusy(_context)) {
        return true;
    }
    // A boolean poll cannot report the completion error. Keep it for
    // the next operation or endAccess() while exposing it in the status.
    _completion_error_pending = !finishTransfer().has_value();
    return false;
}

result_t<void> detail::DeferredTx::requireSupport(MasterAccessor& accessor)
{
    if (accessor._bus != nullptr) {
        if (!supported(accessor.getBus())) {
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }
        return {};
    }
    if (!accessor._handleBound()) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    auto entered = accessor._enterHandleGate(types::bus_kind_t::SPI, bus::BusRole::Master);
    if (!entered.has_value()) {
        return entered;
    }
    // Leaves the gate (and clears the bus set for it) even if the query throws.
    MasterAccessor::HandleGateExit<> gate_exit{accessor};
    if (!supported(accessor.getBus())) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    return {};
}

result_t<bool> detail::DeferredTx::waitStep(MasterAccessor& accessor)
{
    if (!accessor._inOperationAccess() || accessor._bus == nullptr) {
        return false;
    }
    if (accessor._advancing_transfer) {
        return lhal::v2::make_unexpected(error::error_t::BUSY);
    }
    if (accessor._last_transfer_status.completion != bus::CompletionLevel::Accepted) {
        return false;
    }
    auto& bus     = accessor.getBus();
    auto& context = accessor._context;
    if (!bus._operation_slot.valid(context, &bus, bus._lock_owner)) {
        return false;
    }
    detail::TransferProgressScope progress{accessor._advancing_transfer};
    auto stepped = IBus::waitTransferStepOn(bus, context);
    if (!stepped.has_value()) {
        (void)accessor.finishTransfer();
        return stepped;
    }
    if (stepped.value()) {
        return true;
    }
    auto finished = accessor.finishTransfer();
    if (!finished.has_value()) {
        return lhal::v2::make_unexpected(finished.error());
    }
    return false;
}

result_t<void> detail::DeferredTx::begin(MasterAccessor& accessor, bool deferred_tx, bus::EndResult& ending)
{
    return begin(accessor, deferred_tx, ending, accessor.getConfig().lock_wait);
}

result_t<void> detail::DeferredTx::begin(MasterAccessor& accessor, bool deferred_tx, bus::EndResult& ending,
                                         bus::Wait wait)
{
    const auto& runtime = accessor._context.runtime;
    const auto previous = runtime.generation;
    ending              = bus::EndResult::notRun();
    auto begun          = accessor.beginAccessInternal(wait, deferred_tx);
    if (!begun.has_value() && runtime.generation != previous) {
        ending = bus::EndResult::failure(begun.error(), runtime.ending, runtime.ending_error);
        if (runtime.stage == bus::TransferStage::Recover && runtime.ending != bus::EndState::Stuck) {
            ending = bus::EndResult::failure(begun.error(), bus::EndState::Stuck, begun.error());
        }
    }
    return begun;
}

result_t<bool> detail::DeferredTx::poll(MasterAccessor& accessor)
{
    if (!accessor.inAccess()) return true;
    if (accessor._advancing_transfer) return false;
    auto& bus     = accessor.getBus();
    auto& context = accessor._context;
    if (!bus._operation_slot.valid(context, &bus, bus._lock_owner)) {
        return false;
    }
    TransferProgressScope progress{accessor._advancing_transfer};
    auto drained = bus.deferredTxDrainedBackend(context);
    if (!drained.has_value() || !*drained) return drained;
    if (accessor._last_transfer_status.completion == bus::CompletionLevel::Accepted) {
        accessor._completion_error_pending = !accessor.finishTransfer().has_value();
    }
    return true;
}

bus::EndResult detail::DeferredTx::finishStuck(MasterAccessor& accessor, error::error_t error)
{
    // The backend has detached caller storage. Retire the Access without
    // waiting on the descriptors it must keep for recovery.
    auto ended = accessor._endTransferAccess(accessor._context, [&](auto& context) {
        accessor.getBus()._operation_slot.invalidate(context);
        accessor._last_transfer_status.completion = bus::CompletionLevel::Aborted;
        accessor._last_transfer_status.error      = error;
        accessor._last_transfer_status.totals.clear();
        accessor._completion_error_pending = false;
        return bus::EndResult::failure(error, bus::EndState::Stuck, error);
    });
    accessor._leaveHandleGateAfterAccess();
    return ended;
}

bus::EndResult detail::DeferredTx::recover(MasterAccessor& accessor)
{
    // Recovery runs after the Access has ended, so a handle-bound accessor
    // enters the registry gate again for its duration.
    auto entered = accessor._enterHandleGate(types::bus_kind_t::SPI, bus::BusRole::Master);
    if (!entered.has_value()) {
        return bus::EndResult::failure(error::error_t::OK, bus::EndState::Stuck, entered.error());
    }
    auto& bus = accessor.getBus();
    if (bus.isBroken()) {
        accessor._leaveHandleGateNow();
        return bus::EndResult::failure(error::error_t::OK, bus::EndState::Stuck, error::error_t::INVALID_STATE);
    }
    auto locked = bus.acquireAccessLock(accessor, 0);
    if (!locked.has_value()) {
        accessor._leaveHandleGateNow();
        return bus::EndResult::failure(error::error_t::OK, bus::EndState::Stuck, locked.error());
    }
    bus::OperationRuntime runtime;
    runtime.begin(service::sharedNowUs(), bus::WaitFor::ms(0), bus::OperationMode::TxRx);
    auto recovered = bus.recoverAccess(runtime);
    auto unlocked  = bus.releaseAccessLock(accessor);
    if (!unlocked.has_value()) {
        bus.markAccessBroken();
        // The lock may still be held: keep the gate entered so the bus is
        // not closed under it (same rule as a failed Access unlock), and
        // record it so a later end attempt does not leave the gate either.
        accessor._access_unlock_failed = true;
        return bus::EndResult::failure(error::error_t::OK, bus::EndState::Stuck, unlocked.error());
    }
    accessor._leaveHandleGateNow();
    if (!recovered.has_value()) {
        return bus::EndResult::failure(error::error_t::OK, bus::EndState::Stuck, recovered.error());
    }
    return bus::EndResult::released();
}

lhal::v2::result_t<void> MasterAccessor::setConfig(const MasterAccessConfig& cfg)
{
    if (inAccess()) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_STATE);
    }
    if (!detail::validAccessConfig(cfg)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    const bool cs_changed = cfg.pin_cs != _context.config.pin_cs;
    if (_bus != nullptr && cs_changed) {
        initIdlePin(getBus(), cfg.pin_cs);
    }
    _context.config = cfg;
    updateConfigCache();
    if (cs_changed) {
        initIdlePinThroughHandle();
    }
    return {};
}

result_t<void> MasterAccessor::beginAccess()
{
    return beginAccess(_context.config.lock_wait);
}

lhal::v2::result_t<void> MasterAccessor::beginAccess(bus::Wait wait)
{
    return beginAccessInternal(wait, false);
}

result_t<void> MasterAccessor::beginAccessInternal(bus::Wait wait, bool deferred_tx)
{
    // _context is private (so derived accessors cannot write _context.config)
    // and backends are contracted to treat context.config as read-only, so
    // _config_valid stays in sync with construction and setConfig().
    if (!_config_valid) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // The gate is entered before waiting for the bus lock, so a waiting
    // Access also keeps the bus from being closed underneath it.
    auto entered = _enterHandleGate(types::bus_kind_t::SPI, bus::BusRole::Master);
    if (!entered.has_value()) {
        return entered;
    }
    auto begun = _beginOperationAccess(_context, wait, bus::OperationMode::TxRx, [&](auto& context) -> result_t<void> {
        // Hold the Access lock during the capability check and physical begin
        // so the provider cannot be replaced between them.
        if (deferred_tx && !detail::DeferredTx::supported(getBus())) {
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }
        // The configuration was checked on entry: skip the bus-side repeat.
        // _context is private (derived accessors cannot write it), setConfig()
        // refuses while an Access is open, and backends treat context.config
        // as read-only.
        return getBus().beginValidatedOperation(context);
    });
    if (!begun.has_value()) {
        // Leaves only when the bus lock is known to be free.
        _leaveHandleGateAfterAccess();
    }
    return begun;
}

result_t<void> MasterAccessor::endAccess()
{
    return bus::detail::accessEndResult(endAccessInternal());
}

bus::EndResult MasterAccessor::endAccessInternal()
{
    if (_advancing_transfer) {
        return bus::EndResult::failure(error::error_t::BUSY, bus::EndState::NotRun);
    }
    if (!_inOperationAccess()) {
        return bus::EndResult::failure(error::error_t::INVALID_STATE, bus::EndState::NotRun);
    }
    auto result = _endTransferAccess(_context, [&](auto& context) {
        auto waited = finishPendingTransfer();
        auto ended  = getBus().endOperation(context);
        // Waiting belongs to the operation axis. Keep the backend's report
        // of CS release even when its completion operation failed.
        if (!waited.has_value())
            return bus::detail::observedEnd(waited.error(), context.runtime.ending, context.runtime.ending_error);
        return bus::detail::observedEndOperation(ended.has_value() ? error::error_t::OK : ended.error(),
                                                 context.runtime.ending, context.runtime.ending_error);
    });
    // The registry may consider the bus idle only once its lock is known to
    // be released; a failed unlock keeps the gate entered.
    _leaveHandleGateAfterAccess();
    return result;
}

lhal::v2::result_t<bus::TransferStatus> MasterAccessor::getLastTransferStatus(void) const
{
    if (_last_transfer_status.transfer_id == 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    return _last_transfer_status;
}

lhal::v2::result_t<bus::TransferTotals> MasterAccessor::transfer(const TransferDesc& desc,
                                                                 data::ConstDataSpan src_bytes,
                                                                 data::DataSpan dst_bytes)
{
    if ((src_bytes.size != 0 && src_bytes.data == nullptr) || (dst_bytes.size != 0 && dst_bytes.data == nullptr)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (!_inOperationAccess()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    // A pending TX can still be reading this MemorySource when DMA needs
    // its next chunk. Join it before replacing the borrowed span.
    auto previous = finishPendingTransfer();
    if (!previous.has_value()) {
        return lhal::v2::make_unexpected(previous.error());
    }
    // Joined above and nothing ran since, so the second join in
    // startTransfer() would find nothing to do. An empty span is passed as
    // no Source or Sink, so neither is built for it (the joined transfer no
    // longer reads the previous span either).
    if (src_bytes.size != 0) {
        _span_src = data::MemorySource{src_bytes};
    }
    if (dst_bytes.size == 0) {
        return startJoinedTransfer(desc, src_bytes.size ? &_span_src : nullptr, src_bytes.size, nullptr, 0);
    }
    data::MemorySink dst{dst_bytes};
    return startJoinedTransfer(desc, src_bytes.size ? &_span_src : nullptr, src_bytes.size, &dst, dst_bytes.size);
}

lhal::v2::result_t<bus::TransferTotals> MasterAccessor::transfer(const TransferDesc& desc, data::Source* src,
                                                                 size_t tx_len, data::Sink* dst, size_t rx_len)
{
    if (!_inOperationAccess()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    return startTransfer(desc, src, tx_len, dst, rx_len);
}

lhal::v2::result_t<bus::TransferTotals> MasterAccessor::startTransfer(const TransferDesc& desc, data::Source* src,
                                                                      size_t tx_len, data::Sink* dst, size_t rx_len)
{
    auto previous = finishPendingTransfer();
    if (!previous.has_value()) {
        return lhal::v2::make_unexpected(previous.error());
    }
    return startJoinedTransfer(desc, src, tx_len, dst, rx_len);
}

lhal::v2::result_t<bus::TransferTotals> MasterAccessor::startJoinedTransfer(const TransferDesc& desc, data::Source* src,
                                                                            size_t tx_len, data::Sink* dst,
                                                                            size_t rx_len)
{
    detail::TransferProgressScope progress{_advancing_transfer};
    ++_next_transfer_id;
    if (_next_transfer_id == 0) {
        ++_next_transfer_id;
    }
    _last_transfer_status             = {};
    _last_transfer_status.transfer_id = _next_transfer_id;

    auto started = getBus().transferValidated(_context, desc, (src != nullptr && tx_len > 0) ? src : nullptr, tx_len,
                                              (dst != nullptr && rx_len > 0) ? dst : nullptr, rx_len);
    if (!started.has_value()) {
        _last_transfer_status.error = started.error();
        return lhal::v2::make_unexpected(started.error());
    }
    _last_transfer_status.completion = bus::CompletionLevel::Accepted;

    // TX-only DMA can run while the caller does other work. RX must be
    // available to the caller on return, and synchronous backends can
    // publish their completed byte counts immediately.
    //
    // The bus checked the operation slot for this transfer above: the join
    // of the same transfer does not check it again (see
    // IBus::acceptedTransferBusy). A later join (the next transfer,
    // transferBusy(), endAccess()) goes through the checked entries.
    if (src != nullptr && tx_len != 0 && rx_len == 0 && getBus().acceptedTransferBusy(_context)) {
        _last_transfer_status.totals = {tx_len, 0};
        return _last_transfer_status.totals;
    }
    return recordJoin(_last_transfer_status, getBus().waitAcceptedTransfer(_context));
}

result_t<bus::TransferTotals> MasterAccessor::finishTransfer()
{
    detail::TransferProgressScope progress{_advancing_transfer};
    return recordJoin(_last_transfer_status, getBus().waitTransfer(_context));
}

result_t<void> MasterAccessor::finishPendingTransfer()
{
    // Callbacks can observe progress without replacing the active transfer.
    if (_advancing_transfer) {
        return lhal::v2::make_unexpected(error::error_t::BUSY);
    }
    if (_last_transfer_status.completion == bus::CompletionLevel::Accepted) {
        auto finished = finishTransfer();
        if (!finished.has_value()) return lhal::v2::make_unexpected(finished.error());
    }
    if (std::exchange(_completion_error_pending, false)) {
        return lhal::v2::make_unexpected(_last_transfer_status.error);
    }
    return {};
}

lhal::v2::result_t<bus::TransferTotals> MasterAccessor::transferSync(const TransferDesc& desc,
                                                                     data::ConstDataSpan src_bytes,
                                                                     data::DataSpan dst_bytes)
{
    if ((src_bytes.size != 0 && src_bytes.data == nullptr) || (dst_bytes.size != 0 && dst_bytes.data == nullptr)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (_inOperationAccess()) {
        return transfer(desc, src_bytes, dst_bytes);
    }
    data::MemorySource tx_src{src_bytes};
    data::MemorySink rx_dst{dst_bytes};
    return transferSync(desc, (src_bytes.size > 0) ? &tx_src : nullptr, src_bytes.size,
                        (dst_bytes.size > 0) ? &rx_dst : nullptr, dst_bytes.size);
}

lhal::v2::result_t<bus::TransferTotals> MasterAccessor::transferSync(const TransferDesc& desc, data::Source* src,
                                                                     size_t tx_len, data::Sink* dst, size_t rx_len)
{
    const bool borrowed = _inOperationAccess();
    if (!borrowed) {
        auto begun = _beginOneShot(_context, [&] { return beginAccess(); });
        if (!begun.has_value()) {
            return lhal::v2::make_unexpected(begun.error());
        }
    }
    auto transferred = transfer(desc, src, tx_len, dst, rx_len);
    if (borrowed) {
        return transferred;
    }
    if (transferred.has_value() && _last_transfer_status.completion == bus::CompletionLevel::Accepted) {
        transferred = finishTransfer();
    }
    // One-shot helpers report the data result. Close still records any
    // cleanup failure for bus recovery.
    (void)endAccessInternal();
    return transferred;
}

lhal::v2::result_t<size_t> MasterAccessor::write(data::ConstDataSpan src_bytes)
{
    auto r = transferSync(TransferDesc{}, src_bytes, data::DataSpan{});
    if (!r.has_value()) {
        return lhal::v2::make_unexpected(r.error());
    }
    return r->tx;
}

lhal::v2::result_t<size_t> MasterAccessor::write(data::Source& src, size_t len)
{
    auto r = transferSync(TransferDesc{}, &src, len, nullptr, 0);
    if (!r.has_value()) {
        return lhal::v2::make_unexpected(r.error());
    }
    return r->tx;
}

lhal::v2::result_t<size_t> MasterAccessor::read(data::DataSpan dst_bytes)
{
    auto r = transferSync(TransferDesc{}, data::ConstDataSpan{}, dst_bytes);
    if (!r.has_value()) {
        return lhal::v2::make_unexpected(r.error());
    }
    return r->rx;
}

lhal::v2::result_t<size_t> MasterAccessor::read(data::Sink& dst, size_t len)
{
    auto r = transferSync(TransferDesc{}, nullptr, 0, &dst, len);
    if (!r.has_value()) {
        return lhal::v2::make_unexpected(r.error());
    }
    return r->rx;
}

lhal::v2::result_t<size_t> MasterAccessor::write(const uint8_t* src, size_t len)
{
    return write(data::ConstDataSpan{src, len});
}

lhal::v2::result_t<size_t> MasterAccessor::read(uint8_t* dst, size_t len)
{
    return read(data::DataSpan{dst, len});
}

lhal::v2::result_t<size_t> MasterAccessor::writeCommand(data::ConstDataSpan src_bytes)
{
    TransferDesc desc;
    desc.dc_level_valid = true;
    desc.dc_level       = false;
    desc.data_dc_level  = 0;
    auto r              = transferSync(desc, src_bytes, data::DataSpan{});
    if (!r.has_value()) {
        return lhal::v2::make_unexpected(r.error());
    }
    return r->tx;
}

// _context is private (derived accessors cannot write _context.config) and
// backends treat context.config as read-only, so only construction and
// setConfig() refresh _command_bytes / _address_bytes.
lhal::v2::result_t<size_t> MasterAccessor::writeCommand(uint32_t command)
{
    if (_command_bytes == 0) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    const auto desc = makeCommandDesc(_command_bytes, command);
    auto result     = transferSync(desc, data::ConstDataSpan{}, data::DataSpan{});
    if (!result.has_value()) {
        return lhal::v2::make_unexpected(result.error());
    }
    return result->tx;
}

lhal::v2::result_t<size_t> MasterAccessor::writeCommandAddress(uint32_t command, uint32_t address)
{
    if (_command_bytes == 0 || _address_bytes == 0) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    const auto desc = makeCommandAddressDesc(_command_bytes, _address_bytes, command, address, 0);
    auto result     = transferSync(desc, data::ConstDataSpan{}, data::DataSpan{});
    if (!result.has_value()) {
        return lhal::v2::make_unexpected(result.error());
    }
    return result->tx;
}

lhal::v2::result_t<size_t> MasterAccessor::writeCommandData(data::ConstDataSpan src_bytes)
{
    if (src_bytes.size != 0 && src_bytes.data == nullptr) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    const size_t command_bytes = _command_bytes;
    // command_bits == 0 is an error: writeCommandData always requires a
    // command phase. Callers that want a plain write should call write()
    // directly. Silently falling through to write() here would make
    // command_bits optional, contradicting the invariant that the
    // command-sugar family mandates a configured command length.
    if (command_bytes == 0) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    if (command_bytes >= src_bytes.size) {
        return writeCommand(src_bytes);
    }

    auto desc          = makeCommandDesc(static_cast<uint8_t>(command_bytes),
                                         composeBigEndian(data::ConstDataSpan{src_bytes.data, command_bytes}));
    desc.data_dc_level = 1;
    desc.dummy_cycles  = _context.config.write_dummy_cycles;
    auto result        = transferSync(
        desc, data::ConstDataSpan{src_bytes.data + command_bytes, src_bytes.size - command_bytes}, data::DataSpan{});
    if (!result.has_value()) {
        return lhal::v2::make_unexpected(result.error());
    }
    return result->tx;
}

lhal::v2::result_t<size_t> MasterAccessor::writeCommandData(uint32_t command, data::ConstDataSpan src_bytes)
{
    if (_command_bytes == 0) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    auto desc          = makeCommandDesc(_command_bytes, command);
    desc.data_dc_level = 1;
    desc.dummy_cycles  = _context.config.write_dummy_cycles;
    auto result        = transferSync(desc, src_bytes, data::DataSpan{});
    if (!result.has_value()) {
        return lhal::v2::make_unexpected(result.error());
    }
    return result->tx;
}

lhal::v2::result_t<size_t> MasterAccessor::writeCommandData(uint32_t command, data::Source& src, size_t len)
{
    if (_command_bytes == 0) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    auto desc          = makeCommandDesc(_command_bytes, command);
    desc.data_dc_level = 1;
    desc.dummy_cycles  = _context.config.write_dummy_cycles;
    auto result        = transferSync(desc, &src, len, nullptr, 0);
    if (!result.has_value()) {
        return lhal::v2::make_unexpected(result.error());
    }
    return result->tx;
}

lhal::v2::result_t<size_t> MasterAccessor::writeCommandAddressData(uint32_t command, uint32_t address,
                                                                   data::ConstDataSpan src_bytes)
{
    if (_command_bytes == 0 || _address_bytes == 0) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    auto desc =
        makeCommandAddressDesc(_command_bytes, _address_bytes, command, address, _context.config.write_dummy_cycles);
    desc.data_dc_level = 1;
    auto result        = transferSync(desc, src_bytes, data::DataSpan{});
    if (!result.has_value()) {
        return lhal::v2::make_unexpected(result.error());
    }
    return result->tx;
}

lhal::v2::result_t<size_t> MasterAccessor::writeCommandAddressData(uint32_t command, uint32_t address,
                                                                   data::Source& src, size_t len)
{
    if (_command_bytes == 0 || _address_bytes == 0) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    auto desc =
        makeCommandAddressDesc(_command_bytes, _address_bytes, command, address, _context.config.write_dummy_cycles);
    desc.data_dc_level = 1;
    auto result        = transferSync(desc, &src, len, nullptr, 0);
    if (!result.has_value()) {
        return lhal::v2::make_unexpected(result.error());
    }
    return result->tx;
}

lhal::v2::result_t<size_t> MasterAccessor::readCommandData(uint32_t command, data::DataSpan dst_bytes)
{
    if (_command_bytes == 0) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    auto desc          = makeCommandDesc(_command_bytes, command);
    desc.data_dc_level = 1;
    desc.dummy_cycles  = _context.config.read_dummy_cycles;
    auto result        = transferSync(desc, data::ConstDataSpan{}, dst_bytes);
    if (!result.has_value()) {
        return lhal::v2::make_unexpected(result.error());
    }
    return result->rx;
}

lhal::v2::result_t<size_t> MasterAccessor::readCommandData(uint32_t command, data::Sink& dst, size_t len)
{
    if (_command_bytes == 0) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    auto desc          = makeCommandDesc(_command_bytes, command);
    desc.data_dc_level = 1;
    desc.dummy_cycles  = _context.config.read_dummy_cycles;
    auto result        = transferSync(desc, nullptr, 0, &dst, len);
    if (!result.has_value()) {
        return lhal::v2::make_unexpected(result.error());
    }
    return result->rx;
}

lhal::v2::result_t<size_t> MasterAccessor::readCommandAddressData(uint32_t command, uint32_t address,
                                                                  data::DataSpan dst_bytes)
{
    if (_command_bytes == 0 || _address_bytes == 0) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    auto desc =
        makeCommandAddressDesc(_command_bytes, _address_bytes, command, address, _context.config.read_dummy_cycles);
    desc.data_dc_level = 1;
    auto result        = transferSync(desc, data::ConstDataSpan{}, dst_bytes);
    if (!result.has_value()) {
        return lhal::v2::make_unexpected(result.error());
    }
    return result->rx;
}

lhal::v2::result_t<size_t> MasterAccessor::readCommandAddressData(uint32_t command, uint32_t address, data::Sink& dst,
                                                                  size_t len)
{
    if (_command_bytes == 0 || _address_bytes == 0) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    auto desc =
        makeCommandAddressDesc(_command_bytes, _address_bytes, command, address, _context.config.read_dummy_cycles);
    desc.data_dc_level = 1;
    auto result        = transferSync(desc, nullptr, 0, &dst, len);
    if (!result.has_value()) {
        return lhal::v2::make_unexpected(result.error());
    }
    return result->rx;
}

lhal::v2::result_t<size_t> MasterAccessor::sendDummyClock(size_t count)
{
    if (count > 255) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_ARGUMENT);
    }
    TransferDesc desc;
    desc.dummy_cycles = static_cast<uint8_t>(count);
    auto r            = transferSync(desc, data::ConstDataSpan{}, data::DataSpan{});
    if (!r.has_value()) {
        return lhal::v2::make_unexpected(r.error());
    }
    return r->tx;
}

lhal::v2::result_t<void> IBus::beginOperation(bus::OperationContext<MasterAccessConfig>& context)
{
    if (!detail::validAccessConfig(context.config)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return beginValidatedOperation(context);
}

lhal::v2::result_t<void> IBus::beginValidatedOperation(bus::OperationContext<MasterAccessConfig>& context)
{
    auto registered = _operation_slot.registerContext(context, this, _lock_owner);
    if (!registered.has_value()) {
        return registered;
    }
    auto begun = beginOperationBackend(context);
    if (!begun.has_value()) {
        _operation_slot.invalidate(context);
    }
    return begun;
}

lhal::v2::result_t<void> IBus::endOperation(bus::OperationContext<MasterAccessConfig>& context)
{
    if (!_operation_slot.valid(context, this, _lock_owner)) {
        if (_operation_slot.registered(context, this)) {
            if (_operation_slot.restoreRegisteredRuntime(context, this, _lock_owner)) {
                (void)endOperationBackend(context);
            }
            _operation_slot.invalidate(context);
        }
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto ended = endOperationBackend(context);
    _operation_slot.invalidate(context);
    return ended;
}

lhal::v2::result_t<void> IBus::transfer(bus::OperationContext<MasterAccessConfig>& context, const TransferDesc& desc,
                                        data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len)
{
    if (!_operation_slot.valid(context, this, _lock_owner)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    // Structural errors stay in the common layer so every backend, local or
    // remote, rejects them before touching the wire or the Source. Direct
    // callers own their OperationContext and may mutate context.config after
    // beginOperation(), so the public entry always checks the full shape.
    if (!detail::validTransferShape(context.config, desc)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return transferBackend(context, desc, src, tx_len, dst, rx_len);
}

lhal::v2::result_t<void> IBus::transferValidated(bus::OperationContext<MasterAccessConfig>& context,
                                                 const TransferDesc& desc, data::Source* src, size_t tx_len,
                                                 data::Sink* dst, size_t rx_len)
{
    if (!_operation_slot.valid(context, this, _lock_owner)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    // MasterAccessor keeps _context private (so only construction/setConfig()
    // write _context.config) and backends are contracted not to mutate it.
    // Without a per-call override the shape is the validated access config.
    if (desc.override_line_widths && !detail::validTransferShape(context.config, desc)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return transferBackend(context, desc, src, tx_len, dst, rx_len);
}

lhal::v2::result_t<bus::TransferTotals> IBus::waitTransfer(bus::OperationContext<MasterAccessConfig>& context)
{
    if (!_operation_slot.valid(context, this, _lock_owner)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    return waitTransferBackend(context);
}

bool IBus::transferBusy(bus::OperationContext<MasterAccessConfig>& context)
{
    return _operation_slot.valid(context, this, _lock_owner) && transferBusyBackend(context);
}

result_t<bool> IBus::deferredTxDrainedBackend(bus::OperationContext<MasterAccessConfig>& context)
{
    return !transferBusyBackend(context);
}

lhal::v2::result_t<void> IBus::beginOperationBackend(bus::OperationContext<MasterAccessConfig>& context)
{
    (void)context;
    return {};
}

lhal::v2::result_t<void> IBus::endOperationBackend(bus::OperationContext<MasterAccessConfig>& context)
{
    (void)context;
    return {};
}

// ---- staged backend seam: tier-A default (paired drain driving tier B) ----

lhal::v2::result_t<void> IBus::transferBackend(bus::OperationContext<MasterAccessConfig>& context,
                                               const TransferDesc& desc, data::Source* src, size_t tx_len,
                                               data::Sink* dst, size_t rx_len)
{
    _seam_totals = bus::TransferTotals{};

    const size_t tx_total = (src != nullptr) ? tx_len : 0;
    const size_t rx_total = (dst != nullptr) ? rx_len : 0;
    // begin runs before any Source byte is consumed: a tier-B-less bus
    // surfaces begin's UNSUPPORTED with the caller's Source untouched,
    // and the desc meta phases go on the wire even for data-less
    // transfers (sendDummyClock).
    auto begun = beginTransferBackend(context, desc, tx_total, rx_total);
    if (!begun.has_value()) {
        return begun;
    }

    auto drained = bus::drainPairedTransactional(
        src, tx_total, dst, rx_total,
        [&](data::ConstDataSpan tx, data::DataSpan rx) { return transferChunkBackend(context, tx, rx); });

    // Cleanup guarantee: after a successful begin, end runs exactly once,
    // errors included; the first error wins over the end error.
    auto ended = endTransferBackend(context, error::isError(drained.first_error));

    if (error::isError(drained.first_error)) {
        return lhal::v2::make_unexpected(drained.first_error);
    }
    if (!ended.has_value()) {
        return lhal::v2::make_unexpected(ended.error());
    }
    _seam_totals = bus::TransferTotals{drained.sent, drained.received};
    return {};
}

// ---- tier-B defaults: the lowest tier has no functional default ----

lhal::v2::result_t<void> IBus::beginTransferBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                    const TransferDesc& desc, size_t tx_total, size_t rx_total)
{
    (void)context;
    (void)desc;
    (void)tx_total;
    (void)rx_total;
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
}

lhal::v2::result_t<void> IBus::transferChunkBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                    data::ConstDataSpan tx_chunk, data::DataSpan rx_chunk)
{
    (void)context;
    (void)tx_chunk;
    (void)rx_chunk;
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
}

lhal::v2::result_t<void> IBus::endTransferBackend(bus::OperationContext<MasterAccessConfig>& context, bool aborted)
{
    (void)context;
    (void)aborted;
    return {};
}

lhal::v2::result_t<bus::TransferTotals> IBus::waitTransferBackend(bus::OperationContext<MasterAccessConfig>& context)
{
    (void)context;
    auto totals  = _seam_totals;
    _seam_totals = bus::TransferTotals{};
    return totals;
}

bool IBus::transferBusyBackend(bus::OperationContext<MasterAccessConfig>& context)
{
    (void)context;
    return false;
}

}  // namespace lhal::v2::spi
