// SPDX-License-Identifier: MIT

#include "lhal/v2/hal/log.hpp"
#include "lhal/v2/hal/i2c/i2c.hpp"
#include "lhal/v2/hal/bus/global_registry.hpp"
#include "lhal/v2/hal/bus/transfer_drain.hpp"
#include "lhal/v2/hal/error.hpp"

#include <cstring>

namespace lhal::v2::i2c {

result_t<void> detail::StreamTx::requireSupport(MasterAccessor& accessor)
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
    auto entered = accessor._enterHandleGate(types::bus_kind_t::I2C, bus::BusRole::Master);
    if (!entered.has_value()) {
        return entered;
    }
    MasterAccessor::HandleGateExit<> gate_exit{accessor};
    if (!supported(accessor.getBus())) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    return {};
}

result_t<void> detail::StreamTx::start(MasterAccessor& accessor, const TransferDesc& desc, data::Source& source,
                                       size_t tx_len)
{
    if (!accessor._inOperationAccess()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (!supported(accessor.getBus())) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (desc.prefix_len > TransferDesc::PREFIX_CAPACITY) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    ++accessor._next_transfer_id;
    if (accessor._next_transfer_id == 0) {
        ++accessor._next_transfer_id;
    }
    accessor._last_transfer_status             = {};
    accessor._last_transfer_status.transfer_id = accessor._next_transfer_id;

    if (accessor.getBus().transferBusy(accessor._context)) {
        auto previous = accessor.getBus().waitTransfer(accessor._context);
        accessor.rememberTransferEnding();
        if (!previous.has_value()) {
            accessor._last_transfer_status.error      = previous.error();
            accessor._last_transfer_status.completion = bus::CompletionLevel::Aborted;
            accessor._last_transfer_status.stage      = accessor._context.runtime.stage;
            accessor._context.runtime.ending          = bus::EndState::NotRun;
            accessor._context.runtime.ending_error    = error::error_t::OK;
            return lhal::v2::make_unexpected(previous.error());
        }
    }

    accessor._context.runtime.beginTransfer();
    auto& bus = accessor.getBus();
    if (!bus._operation_slot.valid(accessor._context, &bus, bus._lock_owner)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto recovered = bus.recoverAccess(accessor._context.runtime);
    if (!recovered.has_value()) {
        accessor._last_transfer_status.error = recovered.error();
        accessor._last_transfer_status.stage = accessor._context.runtime.stage;
        accessor.rememberTransferEnding();
        return lhal::v2::make_unexpected(recovered.error());
    }
    const auto remaining = bus::remainingWait(accessor._context.runtime, service::sharedNowUs());
    if (!remaining.forever() && remaining.microseconds() == 0) {
        accessor._context.runtime.ending     = bus::EndState::NotRun;
        accessor._context.runtime.stage      = bus::TransferStage::Data;
        accessor._last_transfer_status.error = error::error_t::TIMEOUT_ERROR;
        accessor._last_transfer_status.stage = bus::TransferStage::Data;
        accessor.rememberTransferEnding();
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    auto started = bus.startStreamTxBackend(accessor._context, desc, tx_len > 0 ? &source : nullptr, tx_len);
    if (!started.has_value() || !bus.transferBusyBackend(accessor._context)) {
        bus.rememberTermination(accessor._context.runtime);
    }
    if (!started.has_value()) {
        accessor._last_transfer_status.error = started.error();
        accessor._last_transfer_status.stage = accessor._context.runtime.stage;
        accessor.rememberTransferEnding();
        return lhal::v2::make_unexpected(started.error());
    }
    accessor._last_transfer_status.completion = bus::CompletionLevel::Accepted;
    return {};
}

result_t<detail::StreamTxPollState> detail::StreamTx::poll(MasterAccessor& accessor)
{
    if (!accessor._inOperationAccess()) {
        return StreamTxPollState::Drained;
    }
    auto& bus     = accessor.getBus();
    auto& context = accessor._context;
    if (!bus._operation_slot.valid(context, &bus, bus._lock_owner)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto state = bus.streamTxPollBackend(context);
    if (!state.has_value() || *state != StreamTxPollState::Drained) {
        return state;
    }
    finishTransfer(accessor);
    return StreamTxPollState::Drained;
}

void detail::StreamTx::finishTransfer(MasterAccessor& accessor)
{
    if (!accessor._inOperationAccess()) {
        return;
    }
    if (accessor._last_transfer_status.completion != bus::CompletionLevel::Accepted) {
        return;
    }
    auto waited = accessor.getBus().waitTransfer(accessor._context);
    if (!waited.has_value()) {
        accessor._last_transfer_status.error      = waited.error();
        accessor._last_transfer_status.completion = bus::CompletionLevel::Aborted;
        accessor._last_transfer_status.stage      = accessor._context.runtime.stage;
        accessor.rememberTransferEnding();
        return;
    }
    accessor._last_transfer_status.totals     = waited.value();
    accessor._last_transfer_status.completion = bus::CompletionLevel::Complete;
    accessor.rememberTransferEnding();
}

MasterAccessor::MasterAccessor(IBus& bus, const MasterAccessConfig& access_config)
    : bus::IAccessor{bus}, _context{makeOperationContext(access_config)}
{
}

MasterAccessor::MasterAccessor(std::shared_ptr<IBus> bus, const MasterAccessConfig& access_config)
    : bus::IAccessor{std::move(bus)}, _context{makeOperationContext(access_config)}
{
}

MasterAccessor::MasterAccessor(const BusHandle& bus, const MasterAccessConfig& access_config)
    : _context{makeOperationContext(access_config)}
{
    _handle = bus.token();
}

MasterAccessor::~MasterAccessor()
{
    // Every binding (handle, reference, shared_ptr) holds the bus lock for
    // an open Access; ending it here keeps a destroyed accessor from
    // leaking the lock (and, for a handle, the registry gate entry). A
    // refused end fences the bus as broken instead of leaving it
    // silently locked.
    if (_inOperationAccess()) {
        (void)endAccessInternal();
        if (_inOperationAccess()) {
            _markBusBrokenOnDestroy();
        }
    }
}

lhal::v2::result_t<void> MasterAccessor::bind(const BusHandle& bus)
{
    return _bindHandle(bus.token());
}

lhal::v2::result_t<void> MasterAccessor::unbind(void)
{
    return _unbindAny();
}

IBus& MasterAccessor::getBus(void) const
{
    // `_bus` was upcast from IBus& in the ctor, so the static_cast back is safe.
    return static_cast<IBus&>(*_bus);
}

bool MasterAccessor::transferBusy(void)
{
    // A handle-bound accessor has no bus outside an Access.
    return _bus != nullptr && getBus().transferBusy(_context);
}

lhal::v2::result_t<void> MasterAccessor::setConfig(const MasterAccessConfig& cfg)
{
    if (inAccess()) {
        return lhal::v2::make_unexpected(lhal::v2::error::error_t::INVALID_STATE);
    }
    _context.config = cfg;
    return {};
}

result_t<void> MasterAccessor::beginAccess()
{
    return beginAccess(_context.config.lock_wait);
}

lhal::v2::result_t<void> MasterAccessor::beginAccess(bus::Wait wait)
{
    // The gate is entered before waiting for the bus lock, so a waiting
    // Access also keeps the bus from being closed underneath it.
    auto entered = _enterHandleGate(types::bus_kind_t::I2C, bus::BusRole::Master);
    if (!entered.has_value()) {
        return entered;
    }
    auto begun = _beginOperationAccess(_context, wait, bus::OperationMode::TxRx,
                                       [&](auto& context) { return getBus().beginOperation(context); });
    if (begun.has_value()) {
        _access_ending = bus::EndResult::notRun();
    } else {
        // Leaves only when the bus lock is known to be free. After a failed
        // rollback unlock the gate stays entered, which keeps the bus from
        // being closed under a lock that may still be held.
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
    if (!_inOperationAccess()) return bus::EndResult::failure(error::error_t::INVALID_STATE, bus::EndState::NotRun);
    auto ended_access = _endTransferAccess(_context, [&](auto& context) {
        error::error_t operation = error::error_t::OK;
        if (getBus().transferBusy(context)) {
            auto waited = getBus().waitTransfer(context);
            rememberTransferEnding();
            if (!waited.has_value()) {
                operation = waited.error();
            }
        }
        auto ended = getBus().endOperation(context);
        // STOP belongs to transfer. This no-op close cannot erase its outcome.
        if (operation != error::error_t::OK) {
            return bus::detail::observedEnd(operation, context.runtime.ending, context.runtime.ending_error);
        }
        return bus::detail::observedEndOperation(ended.has_value() ? error::error_t::OK : ended.error(),
                                                 context.runtime.ending, context.runtime.ending_error);
    });
    // Keep this Access's first ending failure even after the bus recovers.
    auto ended = bus::detail::combineEndResults(_access_ending, ended_access);
    // The registry may consider the bus idle only once its lock is known to
    // be released. A failed unlock keeps the gate entered (see beginAccess).
    _leaveHandleGateAfterAccess();
    return ended;
}

void MasterAccessor::rememberTransferEnding()
{
    const auto observed =
        bus::detail::observedEnd(error::error_t::OK, _context.runtime.ending, _context.runtime.ending_error);
    if (observed.ending() == bus::EndState::NotRun && !error::isError(observed.endingError())) return;
    if (_access_ending.ending() != bus::EndState::Stuck && !error::isError(_access_ending.endingError())) {
        // Unknown is absence of proof, not a recorded failure. A later
        // released transaction supplies that proof; known failures stay sticky.
        _access_ending = observed;
    } else {
        _access_ending = bus::detail::combineEndResults(_access_ending, observed);
    }
}

lhal::v2::result_t<bus::TransferStatus> MasterAccessor::getLastTransferStatus(void) const
{
    if (_last_transfer_status.transfer_id == 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    return _last_transfer_status;
}

result_t<bus::TransferTotals> MasterAccessor::transfer(const TransferDesc& desc, data::ConstDataSpan src_bytes,
                                                       data::DataSpan dst_bytes)
{
    if ((src_bytes.size != 0 && src_bytes.data == nullptr) || (dst_bytes.size != 0 && dst_bytes.data == nullptr)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (!_inOperationAccess()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    _span_src = data::MemorySource{src_bytes};
    _span_dst = data::MemorySink{dst_bytes};
    return startTransfer(desc, src_bytes.size ? &_span_src : nullptr, src_bytes.size,
                         dst_bytes.size ? &_span_dst : nullptr, dst_bytes.size);
}

result_t<bus::TransferTotals> MasterAccessor::transfer(const TransferDesc& desc, data::Source* src, size_t tx_len,
                                                       data::Sink* dst, size_t rx_len)
{
    if (!_inOperationAccess()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    return startTransfer(desc, src, tx_len, dst, rx_len);
}

result_t<bus::TransferTotals> MasterAccessor::startTransfer(const TransferDesc& desc, data::Source* src, size_t tx_len,
                                                            data::Sink* dst, size_t rx_len)
{
    ++_next_transfer_id;
    if (_next_transfer_id == 0) {
        ++_next_transfer_id;
    }
    _last_transfer_status             = {};
    _last_transfer_status.transfer_id = _next_transfer_id;

    if (getBus().transferBusy(_context)) {
        auto previous = getBus().waitTransfer(_context);
        rememberTransferEnding();
        if (!previous.has_value()) {
            _last_transfer_status.error      = previous.error();
            _last_transfer_status.completion = bus::CompletionLevel::Aborted;
            _last_transfer_status.stage      = _context.runtime.stage;
            _context.runtime.ending          = bus::EndState::NotRun;
            _context.runtime.ending_error    = error::error_t::OK;
            return lhal::v2::make_unexpected(previous.error());
        }
    }

    _context.runtime.beginTransfer();
    auto started = getBus().transfer(_context, desc, (src != nullptr && tx_len > 0) ? src : nullptr, tx_len,
                                     (dst != nullptr && rx_len > 0) ? dst : nullptr, rx_len);
    if (!started.has_value()) {
        _last_transfer_status.error = started.error();
        _last_transfer_status.stage = _context.runtime.stage;
        rememberTransferEnding();
        return lhal::v2::make_unexpected(started.error());
    }
    _last_transfer_status.completion = bus::CompletionLevel::Accepted;

    auto waited = getBus().waitTransfer(_context);
    if (!waited.has_value()) {
        _last_transfer_status.error      = waited.error();
        _last_transfer_status.completion = bus::CompletionLevel::Aborted;
        _last_transfer_status.stage      = _context.runtime.stage;
        rememberTransferEnding();
        return lhal::v2::make_unexpected(waited.error());
    }
    _last_transfer_status.totals     = waited.value();
    _last_transfer_status.completion = bus::CompletionLevel::Complete;
    rememberTransferEnding();
    return waited;
}

result_t<bus::TransferTotals> MasterAccessor::transferSync(const TransferDesc& desc, data::ConstDataSpan src_bytes,
                                                           data::DataSpan dst_bytes)
{
    if ((src_bytes.size != 0 && src_bytes.data == nullptr) || (dst_bytes.size != 0 && dst_bytes.data == nullptr)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    data::MemorySource tx_src{src_bytes};
    data::MemorySink rx_dst{dst_bytes};
    return transferSync(desc, (src_bytes.size > 0) ? &tx_src : nullptr, src_bytes.size,
                        (dst_bytes.size > 0) ? &rx_dst : nullptr, dst_bytes.size);
}

result_t<bus::TransferTotals> MasterAccessor::transferSync(const TransferDesc& desc, data::Source* src, size_t tx_len,
                                                           data::Sink* dst, size_t rx_len)
{
    const bool borrowed = _inOperationAccess();
    if (!borrowed) {
        auto begun = _beginOneShot(_context, [&] { return beginAccess(); });
        if (!begun.has_value()) {
            return lhal::v2::make_unexpected(begun.error());
        }
    }
    _context.runtime.stop_on_rx_backpressure = dst != nullptr;
    auto transferred                         = transfer(desc, src, tx_len, dst, rx_len);
    _context.runtime.stop_on_rx_backpressure = false;
    if (!borrowed) {
        (void)endAccess();
    }
    return transferred;
}

result_t<size_t> MasterAccessor::write(data::Source& src, size_t len)
{
    auto r = transferSync(TransferDesc{}, &src, len, nullptr, 0);
    if (r.has_value()) return r->tx;
    return lhal::v2::make_unexpected(r.error());
}

result_t<size_t> MasterAccessor::read(data::Sink& dst, size_t len)
{
    auto r = transferSync(TransferDesc{}, nullptr, 0, &dst, len);
    if (r.has_value()) return r->rx;
    return lhal::v2::make_unexpected(r.error());
}

result_t<size_t> MasterAccessor::write(data::ConstDataSpan src_bytes)
{
    auto r = transferSync(TransferDesc{}, src_bytes, data::DataSpan{});
    if (r.has_value()) return r->tx;
    return lhal::v2::make_unexpected(r.error());
}

result_t<size_t> MasterAccessor::read(data::DataSpan dst_bytes)
{
    auto r = transferSync(TransferDesc{}, data::ConstDataSpan{}, dst_bytes);
    if (r.has_value()) return r->rx;
    return lhal::v2::make_unexpected(r.error());
}

result_t<size_t> MasterAccessor::write(const uint8_t* src, size_t len)
{
    return write(data::ConstDataSpan{src, len});
}

result_t<size_t> MasterAccessor::read(uint8_t* dst, size_t len)
{
    return read(data::DataSpan{dst, len});
}

result_t<void> MasterAccessor::probe(void)
{
    TransferDesc desc;
    desc._independent_probe = true;
    auto r                  = transferSync(desc, data::ConstDataSpan{}, data::DataSpan{});
    if (r.has_value()) return {};
    return lhal::v2::make_unexpected(r.error());
}

result_t<void> BusHandle::probe(uint16_t address) const
{
    return probe(address, bus::WaitForever{});
}

result_t<void> BusHandle::probe(uint16_t address, bus::Wait wait, uint32_t freq) const
{
    // Copy first: the probe may run code that overwrites the object holding
    // this handle, and the gate must be left with the token it was entered with.
    const auto entered_token = token();
    auto& registry           = bus::GlobalBusRegistry::instance();
    auto entered             = registry.enterAccess(entered_token, kKind, kRole);
    if (!entered.has_value()) {
        return lhal::v2::make_unexpected(entered.error());
    }
    // The registry verified the slot kind and role, so the bus is an I2C master bus.
    auto probed = static_cast<IBus*>(entered.value())->probe(address, wait, freq);
    auto left   = registry.leaveAccess(entered_token);
    LHAL_ASSERT(left.has_value(), "registry access gate was not entered by this probe");
    (void)left;
    return probed;
}

result_t<void> IBus::probe(uint16_t address)
{
    return probe(address, bus::WaitForever{});
}

result_t<void> IBus::probe(uint16_t address, bus::Wait wait, uint32_t freq)
{
    // Probe communication remains finite even when acquisition waits forever.
    MasterAccessConfig cfg{};
    cfg.lock_wait = wait;
    cfg.address   = address;
    cfg.freq      = freq;
    MasterAccessor sentinel{*this, cfg};
    return sentinel.probe();
}

lhal::v2::result_t<void> IBus::beginOperation(bus::OperationContext<MasterAccessConfig>& context)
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
    rememberTermination(context.runtime);
    _operation_slot.invalidate(context);
    return ended;
}

lhal::v2::result_t<void> IBus::transfer(bus::OperationContext<MasterAccessConfig>& context, const TransferDesc& desc,
                                        data::Source* src, size_t tx_len, data::Sink* dst, size_t rx_len)
{
    if (!_operation_slot.valid(context, this, _lock_owner)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (desc.prefix_len > TransferDesc::PREFIX_CAPACITY) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // Refuse an out-of-range target address for every backend alike, so a
    // remote backend never puts one on its wire.
    if (context.config.address > (context.config.address_is_10bit ? 0x03FFu : 0x007Fu)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // The caller may still hold an explicit Access from a failed transfer.
    // Check the current wire state before issuing another START there too.
    auto recovered = recoverAccess(context.runtime);
    if (!recovered.has_value()) return recovered;
    const auto remaining = bus::remainingWait(context.runtime, service::sharedNowUs());
    if (!remaining.forever() && remaining.microseconds() == 0) {
        context.runtime.ending = bus::EndState::NotRun;
        context.runtime.stage  = bus::TransferStage::Data;
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    auto transferred = transferBackend(context, desc, src, tx_len, dst, rx_len);
    if (!transferred.has_value() || !transferBusyBackend(context)) rememberTermination(context.runtime);
    return transferred;
}

lhal::v2::result_t<bus::TransferTotals> IBus::waitTransfer(bus::OperationContext<MasterAccessConfig>& context)
{
    if (!_operation_slot.valid(context, this, _lock_owner)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto waited = waitTransferBackend(context);
    rememberTermination(context.runtime);
    return waited;
}

bool IBus::transferBusy(bus::OperationContext<MasterAccessConfig>& context)
{
    return _operation_slot.valid(context, this, _lock_owner) && transferBusyBackend(context);
}

void IBus::recordTimeoutDegradation(bool completion_degraded, bool stall_degraded)
{
    if (!completion_degraded && !stall_degraded) return;

    // Count before a vendor call that may never return. The facade shares
    // this storage, so another owner can observe it without taking a lock.
    auto& diagnostics = *_timeout_diagnostics;
    diagnostics.count.fetch_add(1, std::memory_order_relaxed);

    auto atomicOr = [](std::atomic<uint32_t>& target, uint32_t bits, std::memory_order order) -> uint32_t {
        auto current = target.load(std::memory_order_relaxed);
        while (!target.compare_exchange_weak(current, current | bits, order, std::memory_order_relaxed)) {
        }
        return current;
    };

    auto report = [&](uint32_t flag, auto&& emit) {
        if ((diagnostics.warnings.load(std::memory_order_relaxed) & flag) != 0) return;
        if ((atomicOr(diagnostics.reporting, flag, std::memory_order_acquire) & flag) != 0) return;
        struct ReleaseClaim {
            std::atomic<uint32_t>& reporting;
            uint32_t flag;
            ~ReleaseClaim()
            {
                auto current = reporting.load(std::memory_order_relaxed);
                while (!reporting.compare_exchange_weak(current, current & ~flag, std::memory_order_release,
                                                        std::memory_order_relaxed)) {
                }
            }
        } claim{diagnostics.reporting, flag};
        if ((diagnostics.warnings.load(std::memory_order_relaxed) & flag) == 0 && emit()) {
            (void)atomicOr(diagnostics.warnings, flag, std::memory_order_relaxed);
        }
    };

    if (LHAL_CONFIG_LOG_LEVEL >= static_cast<int>(log::Level::Debug) && completion_degraded) {
        report(1u, [] {
            return LHAL_DETAIL_TRY_LOG(
                Debug, "i2c", "I2C vendor completion wait is limited; inspect capabilities and timeoutDegradations()");
        });
    }
    if (LHAL_CONFIG_LOG_LEVEL >= static_cast<int>(log::Level::Warn) && stall_degraded) {
        report(2u, [] {
            return LHAL_DETAIL_TRY_LOG(
                Warn, "i2c",
                "I2C fixed SCL stall timer is looser than requested; inspect maxStallLimit() and "
                "timeoutDegradations()");
        });
    }
}

void IBus::rememberTermination(const bus::OperationRuntime& runtime)
{
    if (runtime.ending == bus::EndState::Stuck) markWireStuck();
}

lhal::v2::result_t<void> IBus::beginOperationBackend(bus::OperationContext<MasterAccessConfig>& context)
{
    (void)context;
    return {};
}

lhal::v2::result_t<void> IBus::endOperationBackend(bus::OperationContext<MasterAccessConfig>& context)
{
    context.runtime.ending = bus::EndState::NotRun;
    return {};
}

// ---- staged backend seam: tier-A default (drain Source/Sink, drive tier B) ----

lhal::v2::result_t<void> IBus::transferBackend(bus::OperationContext<MasterAccessConfig>& context,
                                               const TransferDesc& desc, data::Source* src, size_t tx_len,
                                               data::Sink* dst, size_t rx_len)
{
    context.runtime.ending = bus::EndState::Unknown;
    _seam.resetForTransfer();

    const size_t tx_total = (src != nullptr) ? tx_len : 0;
    const size_t rx_total = (dst != nullptr) ? rx_len : 0;
    auto begun            = beginTransferBackend(context, desc, tx_total, rx_total);
    if (!begun.has_value()) {
        return begun;
    }

    error::error_t first_error = error::error_t::OK;
    size_t sent                = 0;
    size_t received            = 0;
    size_t deferred_advance    = 0;

    if (src != nullptr && tx_len > 0) {
        // The final chunk's span stays borrowed (its advance is deferred
        // past endTransferBackend) so the tier-B default may hold it
        // downstream without copying. The flag is base-internal: overriding
        // backends still must not retain a span beyond the hook call.
        auto drained = bus::drainSourceTransactional(*src, tx_len, [&](data::ConstDataSpan span, bool final_stable) {
            _seam.final_chunk_stable = final_stable;
            _seam.base_chunk         = false;
            auto result              = writeChunkBackend(context, span);
            if (!_seam.base_chunk) _seam.base_staging = false;
            return result;
        });
        first_error  = drained.first_error;
        sent         = drained.sent;
        deferred_advance = drained.deferred_advance;
    }

    if (!error::isError(first_error) && dst != nullptr && rx_len > 0) {
        // A sink that lends nothing degrades the transfer to write-only (the
        // staged write phase must still hit the wire).
        auto lent   = bus::lendSinkOnce(*dst, rx_len, [&](data::DataSpan span) {
            _seam.base_chunk = false;
            auto result      = readChunkBackend(context, span);
            if (!_seam.base_chunk) _seam.base_staging = false;
            return result;
        });
        first_error = lent.first_error;
        received    = lent.received;
    }

    // Cleanup guarantee: after a successful begin, end runs exactly once,
    // errors included; the first error wins over the end error.
    auto ended = endTransferBackend(context, error::isError(first_error));

    if (deferred_advance > 0) {
        auto advanced = src->advance(deferred_advance);
        if (!advanced.has_value() && !error::isError(first_error)) {
            first_error = advanced.error();
        }
    }

    if (error::isError(first_error)) {
        return lhal::v2::make_unexpected(first_error);
    }
    if (!ended.has_value()) {
        return lhal::v2::make_unexpected(ended.error());
    }
    _seam.totals = bus::TransferTotals{sent, received};
    return {};
}

// ---- tier-B defaults: accumulate chunks, call tier C exactly once ----

lhal::v2::result_t<void> IBus::beginTransferBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                    const TransferDesc& desc, size_t tx_total, size_t rx_total)
{
    (void)context;
    _seam.resetForTransfer();
    _seam.base_staging = true;
    _seam.desc         = &desc;
    _seam.tx_total     = tx_total;
    _seam.rx_total     = rx_total;
    // Merging is required only when both a prefix and payload chunks may
    // arrive and tier C cannot chain split buffers; a prefix-only or
    // payload-only transfer passes its single contiguous span copy-free.
    _seam.merge_prefix = !splitPrefixSupportedBackend() && desc.prefix_len > 0 && tx_total > 0;
    if (_seam.merge_prefix) {
        auto staged = seamStageAppend(data::ConstDataSpan{desc.prefix, desc.prefix_len});
        if (!staged.has_value()) context.runtime.ending = bus::EndState::NotRun;
        return staged;
    }
    return {};
}

lhal::v2::result_t<void> IBus::writeChunkBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                 data::ConstDataSpan chunk)
{
    (void)context;
    _seam.base_chunk = true;
    if (!_seam.merge_prefix && _seam.write_chunks == 0 && _seam.final_chunk_stable) {
        // Zero-copy fast path: a single stable chunk covering the whole
        // payload is held by reference until tier C executes.
        _seam.held_tx = chunk;
    } else {
        if (_seam.held_tx.size > 0) {
            // Defensive: a held chunk turned out not to be final; move it
            // into the staging buffer before appending the next one.
            auto flushed = seamStageAppend(_seam.held_tx);
            if (!flushed.has_value()) {
                return flushed;
            }
            _seam.held_tx = data::ConstDataSpan{};
        }
        auto appended = seamStageAppend(chunk);
        if (!appended.has_value()) {
            return appended;
        }
    }
    ++_seam.write_chunks;
    return {};
}

lhal::v2::result_t<void> IBus::readChunkBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                data::DataSpan chunk)
{
    _seam.base_chunk = true;
    if (_seam.executed) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    return seamExecute(context, chunk);
}

lhal::v2::result_t<void> IBus::endTransferBackend(bus::OperationContext<MasterAccessConfig>& context, bool aborted)
{
    result_t<void> result{};
    if (_seam.base_staging && !_seam.executed) {
        // Only the base staging path proves that wire was untouched. A custom
        // chunk hook keeps its own ending, and must not trigger an extra probe.
        context.runtime.ending = bus::EndState::NotRun;
    }
    if (!aborted && _seam.base_staging && !_seam.executed) {
        // Write-only transfer or probe path: tier C runs here. A transfer
        // with no write content that DECLARED a read phase must not reach
        // tier C as an all-empty (= probe) call: a sink that legally lends
        // zero bytes (backpressure) would otherwise morph a pure read into
        // a device-visible ADDR|W transaction. Probe stays reserved for
        // transfers whose declaration carried no read phase at all.
        const bool write_content =
            (_seam.staged_len > 0) || (_seam.held_tx.size > 0) || (_seam.desc != nullptr && _seam.desc->prefix_len > 0);
        if (write_content || _seam.rx_total == 0) {
            result = seamExecute(context, data::DataSpan{});
        }
    }
    // Keep a block-sized staging buffer for reuse; release an oversized one
    // so a single large transfer does not pin its peak allocation forever.
    if (_seam.stage.size() > memory::Allocator::tempBlockSize()) {
        _seam.stage.reset();
    }
    _seam.held_tx    = data::ConstDataSpan{};
    _seam.staged_len = 0;
    return result;
}

lhal::v2::result_t<void> IBus::transferContiguousBackend(bus::OperationContext<MasterAccessConfig>& context,
                                                         const TransferDesc& desc, data::ConstDataSpan prefix,
                                                         data::ConstDataSpan tx, data::DataSpan rx)
{
    (void)context;
    (void)desc;
    (void)prefix;
    (void)tx;
    (void)rx;
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
}

bool IBus::splitPrefixSupportedBackend(void) const
{
    return false;
}

lhal::v2::result_t<void> IBus::seamStageAppend(data::ConstDataSpan span)
{
    if (span.size == 0) {
        return {};
    }
    if (span.data == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (span.size > static_cast<size_t>(-1) - _seam.staged_len) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    const size_t required = _seam.staged_len + span.size;
    if (required > _seam.stage.size()) {
        const size_t block = memory::Allocator::tempBlockSize();
        size_t new_capacity;
        if (required > static_cast<size_t>(-1) - (block - 1u)) {
            new_capacity = required;
        } else {
            new_capacity = ((required + block - 1u) / block) * block;
        }
        const size_t current = _seam.stage.size();
        if (current > 0 && current <= (static_cast<size_t>(-1) / 2u) && current * 2u > new_capacity) {
            new_capacity = current * 2u;
        }
        if (!_seam.stage) {
            _seam.stage = memory::TempBuffer{memory::defaultAllocator(), new_capacity};
            if (!_seam.stage) {
                return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
            }
        } else if (!_seam.stage.reallocate(new_capacity)) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }
    }
    std::memcpy(static_cast<uint8_t*>(_seam.stage.data()) + _seam.staged_len, span.data, span.size);
    _seam.staged_len += span.size;
    return {};
}

lhal::v2::result_t<void> IBus::seamExecute(bus::OperationContext<MasterAccessConfig>& context, data::DataSpan rx)
{
    // Source/Sink staging can consume the interval after the public entry
    // check. Recheck immediately before the single contiguous wire call.
    const auto remaining = bus::remainingWait(context.runtime, service::sharedNowUs());
    if (!remaining.forever() && remaining.microseconds() == 0) {
        context.runtime.ending = bus::EndState::NotRun;
        context.runtime.stage  = bus::TransferStage::Data;
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    context.runtime.ending = bus::EndState::Unknown;
    _seam.executed         = true;
    static const TransferDesc kEmptyDesc{};
    const TransferDesc* desc = (_seam.desc != nullptr) ? _seam.desc : &kEmptyDesc;

    const data::ConstDataSpan payload =
        (_seam.held_tx.size > 0)
            ? _seam.held_tx
            : data::ConstDataSpan{static_cast<const uint8_t*>(_seam.stage.data()), _seam.staged_len};

    data::ConstDataSpan prefix{};
    data::ConstDataSpan tx{};
    if (_seam.merge_prefix) {
        tx = payload;  // staging holds prefix + payload merged
    } else if (desc->prefix_len > 0 && splitPrefixSupportedBackend()) {
        prefix = data::ConstDataSpan{desc->prefix, desc->prefix_len};
        tx     = payload;
    } else if (desc->prefix_len > 0) {
        // No payload arrived (merge would have been chosen otherwise):
        // the prefix is already contiguous, pass it as the tx span.
        tx = data::ConstDataSpan{desc->prefix, desc->prefix_len};
    } else {
        tx = payload;
    }
    return transferContiguousBackend(context, *desc, prefix, tx, rx);
}

lhal::v2::result_t<bus::TransferTotals> IBus::waitTransferBackend(bus::OperationContext<MasterAccessConfig>& context)
{
    (void)context;
    auto totals  = _seam.totals;
    _seam.totals = bus::TransferTotals{};
    return totals;
}

bool IBus::transferBusyBackend(bus::OperationContext<MasterAccessConfig>& context)
{
    (void)context;
    return false;
}

}  // namespace lhal::v2::i2c
