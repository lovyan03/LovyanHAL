// SPDX-License-Identifier: MIT
#ifndef LHAL_I2S_I2S_INL_
#define LHAL_I2S_I2S_INL_

#include "lhal/v2/hal/i2s/i2s.hpp"
#include "lhal/v2/hal/bus/global_registry.hpp"

namespace lhal::v2::i2s {

namespace {

bool supportsAudioFormat(const AccessConfig& cfg)
{
    return cfg.bits_per_sample == 16 && (cfg.channels == 1 || cfg.channels == 2);
}

}  // namespace

detail::ScopedWriteTimeout::ScopedWriteTimeout(TxAccessor& accessor, bus::Wait timeout)
    : _accessor{accessor}, _saved{accessor._context.config.write_timeout}
{
    _accessor._context.config.write_timeout = timeout;
}

detail::ScopedWriteTimeout::~ScopedWriteTimeout()
{
    _accessor._context.config.write_timeout = _saved;
}

detail::ScopedReadTimeout::ScopedReadTimeout(RxAccessor& accessor, bus::Wait timeout)
    : _accessor{accessor}, _saved{accessor._context.config.read_timeout}
{
    _accessor._context.config.read_timeout = timeout;
}

detail::ScopedReadTimeout::~ScopedReadTimeout()
{
    _accessor._context.config.read_timeout = _saved;
}

TxAccessor::TxAccessor(IBus& bus, const AccessConfig& access_config)
    : bus::IAccessor{bus}, _context{makeOperationContext(access_config)}
{
}

TxAccessor::TxAccessor(std::shared_ptr<IBus> bus, const AccessConfig& access_config)
    : bus::IAccessor{std::move(bus)}, _context{makeOperationContext(access_config)}
{
}

TxAccessor::TxAccessor(const BusHandle& bus, const AccessConfig& access_config)
    : _context{makeOperationContext(access_config)}
{
    _handle = bus.token();
}

TxAccessor::~TxAccessor()
{
    // Every binding (handle, reference, shared_ptr) holds the channel
    // lock for an open Access; ending it here keeps a destroyed accessor
    // from leaking the lock (and, for a handle, the registry gate
    // entry). A refused end fences the bus as broken instead of leaving
    // it silently locked.
    if (_inOperationAccess()) {
        (void)endAccessInternal();
        if (_inOperationAccess()) {
            _markBusBrokenOnDestroy();
        }
    }
}

result_t<void> TxAccessor::bind(const BusHandle& bus)
{
    return _bindHandle(bus.token());
}

result_t<void> TxAccessor::unbind(void)
{
    return _unbindAny();
}

bool TxAccessor::channelHeldByCurrentTask(void)
{
    if (_bus != nullptr) {
        return getBus().channelOwnedByCurrentTask(Channel::Tx);
    }
    if (!_handleBound() || !_enterHandleGate(types::bus_kind_t::I2S, bus::BusRole::Master).has_value()) {
        return false;
    }
    HandleGateExit<> gate_exit{*this};
    return getBus().channelOwnedByCurrentTask(Channel::Tx);
}

IBus& TxAccessor::getBus(void) const
{
    return static_cast<IBus&>(bus::IAccessor::getBus());
}

result_t<void> TxAccessor::setConfig(const AccessConfig& cfg)
{
    if (inAccess()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (!supportsAudioFormat(cfg)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    _context.config = cfg;
    return {};
}

result_t<void> TxAccessor::beginAccess()
{
    return beginAccess(_context.config.lock_wait);
}

result_t<void> TxAccessor::beginAccess(bus::Wait wait)
{
    return beginWithInterval(wait, nullptr);
}

result_t<void> TxAccessor::beginWithin(const bus::OperationRuntime& interval)
{
    return beginWithInterval(interval.budget, &interval);
}

result_t<void> TxAccessor::beginWithInterval(bus::Wait wait, const bus::OperationRuntime* interval)
{
    if (!supportsAudioFormat(_context.config)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // The gate is entered before waiting for the channel lock, so a waiting
    // Access also keeps the bus from being closed underneath it.
    auto entered = _enterHandleGate(types::bus_kind_t::I2S, bus::BusRole::Master);
    if (!entered.has_value()) {
        return entered;
    }
    auto begun = _beginOperationAccess(
        _context, wait, bus::OperationMode::Tx,
        [&](uint32_t remaining_ms) { return getBus().lockChannel(*this, Channel::Tx, remaining_ms); },
        [&] { return getBus().unlockChannel(*this, Channel::Tx); },
        [&](auto& context) { return getBus().beginOperation(context); }, interval);
    if (!begun.has_value()) {
        // Leaves only when the channel lock is known to be free.
        _leaveHandleGateAfterAccess();
    }
    return begun;
}

result_t<void> TxAccessor::endAccess()
{
    return bus::detail::accessEndResult(endAccessInternal());
}

bus::EndResult TxAccessor::endAccessInternal()
{
    if (!_inOperationAccess()) {
        return bus::EndResult::failure(error::error_t::INVALID_STATE, bus::EndState::NotRun);
    }
    auto ended = _endTransferAccess(
        _context,
        [&](auto& context) {
            auto result = getBus().endOperation(context);
            return bus::detail::observedEndOperation(result.has_value() ? error::error_t::OK : result.error(),
                                                     context.runtime.ending, context.runtime.ending_error);
        },
        [&] { return getBus().unlockChannel(*this, Channel::Tx); });
    // The registry may consider the channel idle only once its lock is known
    // to be released; a failed unlock keeps the gate entered.
    _leaveHandleGateAfterAccess();
    return ended;
}

result_t<bus::TransferStatus> TxAccessor::getLastTransferStatus(void) const
{
    if (_last_transfer_status.transfer_id == 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    return _last_transfer_status;
}

void TxAccessor::recordTransferResult(const result_t<size_t>& result, size_t requested)
{
    if (++_next_transfer_id == 0) {
        ++_next_transfer_id;
    }
    _last_transfer_status             = {};
    _last_transfer_status.transfer_id = _next_transfer_id;
    if (!result.has_value()) {
        // Bytes advanced before the failure already reached the DMA; keep
        // them as the caller's retry boundary (mirror of the RX branch).
        _last_transfer_status.totals.tx  = _context.runtime.transfer_progress;
        _last_transfer_status.error      = result.error();
        _last_transfer_status.completion = bus::CompletionLevel::Aborted;
        return;
    }
    _last_transfer_status.totals.tx = result.value();
    _last_transfer_status.completion =
        result.value() == requested ? bus::CompletionLevel::Complete : bus::CompletionLevel::Partial;
}

result_t<size_t> TxAccessor::write(data::ConstDataSpan src_bytes)
{
    _last_write_accepted = 0;
    if (src_bytes.size != 0 && src_bytes.data == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    data::MemorySource src{src_bytes};
    return write(src, src_bytes.size);
}

result_t<size_t> TxAccessor::write(data::Source& src, size_t len)
{
    _last_write_accepted = 0;
    const bool borrowed  = inAccess();
    if (!borrowed) {
        auto begun = _beginOneShot(_context, [&] { return beginAccess(); });
        if (!begun.has_value()) {
            return lhal::v2::make_unexpected(begun.error());
        }
    }
    auto written = writeInCurrentAccess(src, len);
    if (!written.has_value()) {
        // Keep the accepted prefix available to upstreams that retry.
        _last_write_accepted = _context.runtime.transfer_progress;
    }
    if (!borrowed) (void)endAccessInternal();
    return written;
}

result_t<size_t> TxAccessor::writeInCurrentAccess(data::Source& src, size_t len)
{
    if (!inAccess()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto written = getBus().write(_context, &src, len);
    recordTransferResult(written, len);
    return written;
}

result_t<size_t> TxAccessor::write(const uint8_t* src, size_t len)
{
    return write(data::ConstDataSpan{src, len});
}

result_t<size_t> TxAccessor::writableBytes(void)
{
    const bool borrowed = inAccess();
    if (!borrowed) {
        auto begun = _beginOneShot(_context, [&] { return beginAccess(); });
        if (!begun.has_value()) {
            return lhal::v2::make_unexpected(begun.error());
        }
    }
    auto writable = getBus().writableBytes(_context);
    if (!borrowed) (void)endAccessInternal();
    return writable;
}

RxAccessor::RxAccessor(IBus& bus, const AccessConfig& access_config)
    : bus::IAccessor{bus}, _context{makeOperationContext(access_config)}
{
}

RxAccessor::RxAccessor(std::shared_ptr<IBus> bus, const AccessConfig& access_config)
    : bus::IAccessor{std::move(bus)}, _context{makeOperationContext(access_config)}
{
}

RxAccessor::RxAccessor(const BusHandle& bus, const AccessConfig& access_config)
    : _context{makeOperationContext(access_config)}
{
    _handle = bus.token();
}

RxAccessor::~RxAccessor()
{
    // See TxAccessor::~TxAccessor: every binding ends its Access here.
    if (_inOperationAccess()) {
        (void)endAccessInternal();
        if (_inOperationAccess()) {
            _markBusBrokenOnDestroy();
        }
    }
}

result_t<void> RxAccessor::bind(const BusHandle& bus)
{
    return _bindHandle(bus.token());
}

result_t<void> RxAccessor::unbind(void)
{
    return _unbindAny();
}

bool RxAccessor::channelHeldByCurrentTask(void)
{
    if (_bus != nullptr) {
        return getBus().channelOwnedByCurrentTask(Channel::Rx);
    }
    if (!_handleBound() || !_enterHandleGate(types::bus_kind_t::I2S, bus::BusRole::Master).has_value()) {
        return false;
    }
    HandleGateExit<> gate_exit{*this};
    return getBus().channelOwnedByCurrentTask(Channel::Rx);
}

IBus& RxAccessor::getBus(void) const
{
    return static_cast<IBus&>(bus::IAccessor::getBus());
}

result_t<void> RxAccessor::setConfig(const AccessConfig& cfg)
{
    if (inAccess()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (!supportsAudioFormat(cfg)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    _context.config = cfg;
    return {};
}

result_t<void> RxAccessor::beginAccess()
{
    return beginAccess(_context.config.lock_wait);
}

result_t<void> RxAccessor::beginAccess(bus::Wait wait)
{
    return beginWithInterval(wait, nullptr);
}

result_t<void> RxAccessor::beginWithin(const bus::OperationRuntime& interval)
{
    return beginWithInterval(interval.budget, &interval);
}

result_t<void> RxAccessor::beginWithInterval(bus::Wait wait, const bus::OperationRuntime* interval)
{
    if (!supportsAudioFormat(_context.config)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // The gate is entered before waiting for the channel lock, so a waiting
    // Access also keeps the bus from being closed underneath it.
    auto entered = _enterHandleGate(types::bus_kind_t::I2S, bus::BusRole::Master);
    if (!entered.has_value()) {
        return entered;
    }
    auto begun = _beginOperationAccess(
        _context, wait, bus::OperationMode::Rx,
        [&](uint32_t remaining_ms) { return getBus().lockChannel(*this, Channel::Rx, remaining_ms); },
        [&] { return getBus().unlockChannel(*this, Channel::Rx); },
        [&](auto& context) { return getBus().beginOperation(context); }, interval);
    if (!begun.has_value()) {
        // Leaves only when the channel lock is known to be free.
        _leaveHandleGateAfterAccess();
    }
    return begun;
}

result_t<void> RxAccessor::endAccess()
{
    return bus::detail::accessEndResult(endAccessInternal());
}

bus::EndResult RxAccessor::endAccessInternal()
{
    if (!_inOperationAccess()) {
        return bus::EndResult::failure(error::error_t::INVALID_STATE, bus::EndState::NotRun);
    }
    auto ended = _endTransferAccess(
        _context,
        [&](auto& context) {
            auto result = getBus().endOperation(context);
            return bus::detail::observedEndOperation(result.has_value() ? error::error_t::OK : result.error(),
                                                     context.runtime.ending, context.runtime.ending_error);
        },
        [&] { return getBus().unlockChannel(*this, Channel::Rx); });
    // The registry may consider the channel idle only once its lock is known
    // to be released; a failed unlock keeps the gate entered.
    _leaveHandleGateAfterAccess();
    return ended;
}

result_t<bus::TransferStatus> RxAccessor::getLastTransferStatus(void) const
{
    if (_last_transfer_status.transfer_id == 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    return _last_transfer_status;
}

void RxAccessor::recordTransferResult(const result_t<size_t>& result, size_t requested)
{
    if (++_next_transfer_id == 0) {
        ++_next_transfer_id;
    }
    _last_transfer_status             = {};
    _last_transfer_status.transfer_id = _next_transfer_id;
    if (!result.has_value()) {
        _last_transfer_status.totals.rx  = _context.runtime.transfer_progress;
        _last_transfer_status.error      = result.error();
        _last_transfer_status.completion = bus::CompletionLevel::Aborted;
        return;
    }
    _last_transfer_status.totals.rx = result.value();
    _last_transfer_status.completion =
        result.value() == requested ? bus::CompletionLevel::Complete : bus::CompletionLevel::Partial;
}

result_t<size_t> RxAccessor::read(data::DataSpan dst_bytes)
{
    if (dst_bytes.size != 0 && dst_bytes.data == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    data::MemorySink sink{dst_bytes};
    return read(sink, dst_bytes.size);
}

result_t<size_t> RxAccessor::read(data::Sink& dst, size_t len)
{
    const bool borrowed = inAccess();
    if (!borrowed) {
        auto begun = _beginOneShot(_context, [&] { return beginAccess(); });
        if (!begun.has_value()) {
            return lhal::v2::make_unexpected(begun.error());
        }
    }
    auto read_result = readInCurrentAccess(dst, len);
    if (!borrowed) (void)endAccessInternal();
    return read_result;
}

result_t<size_t> RxAccessor::readInCurrentAccess(data::Sink& dst, size_t len)
{
    if (!inAccess()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto read_result = getBus().read(_context, &dst, len);
    recordTransferResult(read_result, len);
    return read_result;
}

result_t<size_t> RxAccessor::read(uint8_t* dst, size_t len)
{
    return read(data::DataSpan{dst, len});
}

result_t<size_t> RxAccessor::readableBytes(void)
{
    const bool borrowed = inAccess();
    if (!borrowed) {
        auto begun = _beginOneShot(_context, [&] { return beginAccess(); });
        if (!begun.has_value()) {
            return lhal::v2::make_unexpected(begun.error());
        }
    }
    auto readable = getBus().readableBytes(_context);
    if (!borrowed) (void)endAccessInternal();
    return readable;
}

Accessor::Accessor(IBus& bus, const AccessConfig& access_config) : _tx{bus, access_config}, _rx{bus, access_config}
{
    wireLockPeers();
}

Accessor::Accessor(std::shared_ptr<IBus> bus, const AccessConfig& access_config)
    : _tx{bus, access_config}, _rx{std::move(bus), access_config}
{
    wireLockPeers();
}

Accessor::Accessor(const BusHandle& bus, const AccessConfig& access_config)
    : _tx{bus, access_config}, _rx{bus, access_config}
{
    wireLockPeers();
}

result_t<void> Accessor::bind(const BusHandle& bus)
{
    if (!bus.valid()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (!_tx._canRebind() || !_rx._canRebind()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto tx_res = _tx.bind(bus);
    if (!tx_res.has_value()) {
        return tx_res;
    }
    auto rx_res = _rx.bind(bus);
    if (!rx_res.has_value()) {
        return rx_res;
    }
    return {};
}

result_t<void> Accessor::unbind(void)
{
    if (!_tx._canRebind() || !_rx._canRebind()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto tx_res = _tx.unbind();
    if (!tx_res.has_value()) {
        return tx_res;
    }
    auto rx_res = _rx.unbind();
    if (!rx_res.has_value()) {
        return rx_res;
    }
    return {};
}

IBus& Accessor::getBus(void) const
{
    // A handle-bound idle channel holds no bus pointer, so prefer the
    // channel that is in an Access.
    if (_tx.inAccess()) {
        return _tx.getBus();
    }
    if (_rx.inAccess()) {
        return _rx.getBus();
    }
    return _tx.getBus();
}

result_t<void> Accessor::setConfig(const AccessConfig& cfg)
{
    if (inAccess()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto tx_result = _tx.setConfig(cfg);
    if (!tx_result.has_value()) {
        return tx_result;
    }
    return _rx.setConfig(cfg);
}

result_t<void> Accessor::beginAccess()
{
    return beginAccess(bus::detail::shorterWait(_tx.getConfig().lock_wait, _rx.getConfig().lock_wait));
}

result_t<void> Accessor::beginAccess(bus::Wait wait)
{
    if (_combined_active || _tx.inAccess() || _rx.inAccess()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (!supportsAudioFormat(_tx.getConfig()) || !supportsAudioFormat(_rx.getConfig())) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    // Check both channels before waiting on either: owning RX while waiting
    // for another task's TX would otherwise hide a self-acquisition conflict.
    if (_tx.channelHeldByCurrentTask() || _rx.channelHeldByCurrentTask()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    bus::OperationRuntime runtime;
    runtime.begin(service::sharedNowUs(), wait, bus::OperationMode::TxRx);
    auto tx_result = _tx.beginWithin(runtime);
    if (!tx_result.has_value()) {
        return tx_result;
    }
    auto rx_result = _rx.beginWithin(runtime);
    if (!rx_result.has_value()) {
        (void)_tx.endAccessInternal();
        return rx_result;
    }
    _combined_active = true;
    return {};
}

result_t<void> Accessor::endAccess()
{
    return bus::detail::accessEndResult(endAccessInternal());
}

bus::EndResult Accessor::endAccessInternal()
{
    if (!_combined_active) {
        return bus::EndResult::failure(error::error_t::INVALID_STATE, bus::EndState::NotRun);
    }
    auto rx_result   = bus::detail::AccessEnd::finish(_rx);
    auto tx_result   = bus::detail::AccessEnd::finish(_tx);
    _combined_active = false;
    return bus::detail::combineEndResults(rx_result, tx_result);
}

result_t<size_t> Accessor::write(data::ConstDataSpan src_bytes)
{
    if (src_bytes.size != 0 && src_bytes.data == nullptr) {
        return _tx.write(src_bytes);  // Refuses it and clears the accepted count of the previous write.
    }
    data::MemorySource src{src_bytes};
    return write(src, src_bytes.size);
}

result_t<size_t> Accessor::write(data::Source& src, size_t len)
{
    auto before = _tx.getLastTransferStatus();
    auto result = _tx.write(src, len);
    adoptTransferStatus(before, _tx.getLastTransferStatus());
    return result;
}

result_t<size_t> Accessor::write(const uint8_t* src, size_t len)
{
    return write(data::ConstDataSpan{src, len});
}

result_t<size_t> Accessor::writableBytes(void)
{
    return _tx.writableBytes();
}

result_t<size_t> Accessor::read(data::DataSpan dst_bytes)
{
    if (dst_bytes.size != 0 && dst_bytes.data == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    data::MemorySink dst{dst_bytes};
    return read(dst, dst_bytes.size);
}

result_t<size_t> Accessor::read(data::Sink& dst, size_t len)
{
    auto before = _rx.getLastTransferStatus();
    auto result = _rx.read(dst, len);
    adoptTransferStatus(before, _rx.getLastTransferStatus());
    return result;
}

result_t<size_t> Accessor::read(uint8_t* dst, size_t len)
{
    return read(data::DataSpan{dst, len});
}

result_t<bus::TransferTotals> Accessor::transfer(data::Source& src, size_t tx_len, data::Sink& dst, size_t rx_len)
{
    if (tx_len == 0 && rx_len == 0) {
        // Record the no-op as a completed transfer, as uart::Accessor does.
        recordTransferResult(result_t<bus::TransferTotals>{bus::TransferTotals{}}, 0, 0);
        return bus::TransferTotals{};
    }

    const bool tx_borrowed = tx_len == 0 || _tx.inAccess();
    const bool rx_borrowed = rx_len == 0 || _rx.inAccess();
    bool tx_opened         = false;
    bool rx_opened         = false;

    const auto wait = tx_len == 0   ? _rx.getConfig().lock_wait
                      : rx_len == 0 ? _tx.getConfig().lock_wait
                                    : bus::detail::shorterWait(_tx.getConfig().lock_wait, _rx.getConfig().lock_wait);
    bus::OperationRuntime runtime;
    runtime.begin(service::sharedNowUs(), wait, bus::OperationMode::TxRx);

    auto begin = [&]() -> result_t<void> {
        if ((tx_len != 0 && !tx_borrowed && _tx.channelHeldByCurrentTask()) ||
            (rx_len != 0 && !rx_borrowed && _rx.channelHeldByCurrentTask())) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        if (tx_len != 0 && !tx_borrowed) {
            auto tx_result = _tx.beginWithin(runtime);
            if (!tx_result.has_value()) {
                return tx_result;
            }
            _tx._context.runtime.limitQueueWait(runtime.started_us, runtime.budget);
            tx_opened = true;
        }
        if (rx_len != 0 && !rx_borrowed) {
            auto rx_result = _rx.beginWithin(runtime);
            if (!rx_result.has_value()) {
                if (tx_opened) {
                    (void)_tx.endAccessInternal();
                    tx_opened = false;
                }
                return rx_result;
            }
            _rx._context.runtime.limitQueueWait(runtime.started_us, runtime.budget);
            rx_opened = true;
        }
        return {};
    };

    auto body = [&]() -> result_t<bus::TransferTotals> {
        result_t<bus::TransferTotals> transferred;
        if (tx_len == 0) {
            auto read_result = _rx.getBus().read(_rx._context, &dst, rx_len);
            if (read_result.has_value()) {
                transferred = bus::TransferTotals{0, read_result.value()};
            } else {
                transferred = lhal::v2::make_unexpected(read_result.error());
            }
        } else if (rx_len == 0) {
            auto write_result = _tx.getBus().write(_tx._context, &src, tx_len);
            if (write_result.has_value()) {
                transferred = bus::TransferTotals{write_result.value(), 0};
            } else {
                transferred = lhal::v2::make_unexpected(write_result.error());
            }
        } else {
            transferred = _tx.getBus().transfer(_tx._context, _rx._context, &src, tx_len, &dst, rx_len);
        }
        recordTransferResult(transferred, tx_len, rx_len);
        return transferred;
    };

    auto end = [&]() {
        if (rx_opened) {
            (void)_rx.endAccessInternal();
        }
        if (tx_opened) {
            (void)_tx.endAccessInternal();
        }
    };

    auto begun = begin();
    if (!begun.has_value()) {
        return lhal::v2::make_unexpected(begun.error());
    }
    auto result = body();
    end();
    return result;
}

result_t<bus::TransferStatus> Accessor::getLastTransferStatus(void) const
{
    if (_last_transfer_status.transfer_id == 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    return _last_transfer_status;
}

void Accessor::adoptTransferStatus(const result_t<bus::TransferStatus>& before,
                                   const result_t<bus::TransferStatus>& after)
{
    if (!after.has_value() || (before.has_value() && before->transfer_id == after->transfer_id)) {
        return;
    }
    if (++_next_transfer_id == 0) {
        ++_next_transfer_id;
    }
    _last_transfer_status             = after.value();
    _last_transfer_status.transfer_id = _next_transfer_id;
}

void Accessor::recordTransferResult(const result_t<bus::TransferTotals>& result, size_t requested_tx,
                                    size_t requested_rx)
{
    if (++_next_transfer_id == 0) {
        ++_next_transfer_id;
    }
    _last_transfer_status             = {};
    _last_transfer_status.transfer_id = _next_transfer_id;
    if (!result.has_value()) {
        // An unused direction reports 0, not a stale progress count.
        _last_transfer_status.totals.tx  = requested_tx != 0 ? _tx._context.runtime.transfer_progress : 0;
        _last_transfer_status.totals.rx  = requested_rx != 0 ? _rx._context.runtime.transfer_progress : 0;
        _last_transfer_status.error      = result.error();
        _last_transfer_status.completion = bus::CompletionLevel::Aborted;
        return;
    }
    _last_transfer_status.totals     = result.value();
    _last_transfer_status.completion = result->tx == requested_tx && result->rx == requested_rx
                                           ? bus::CompletionLevel::Complete
                                           : bus::CompletionLevel::Partial;
}

result_t<bus::TransferTotals> Accessor::transfer(data::ConstDataSpan src_bytes, data::DataSpan dst_bytes)
{
    if ((src_bytes.size != 0 && src_bytes.data == nullptr) || (dst_bytes.size != 0 && dst_bytes.data == nullptr)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    data::MemorySource src{src_bytes};
    data::MemorySink dst{dst_bytes};
    return transfer(src, src_bytes.size, dst, dst_bytes.size);
}

result_t<size_t> Accessor::readableBytes(void)
{
    return _rx.readableBytes();
}

bus::OperationSlot* IBus::operationSlot(bus::OperationContext<AccessConfig>& context)
{
    if (context.runtime.mode == bus::OperationMode::Tx) {
        return &_tx_operation_slot;
    }
    if (context.runtime.mode == bus::OperationMode::Rx) {
        return &_rx_operation_slot;
    }
    return nullptr;
}

const bus::OperationSlot* IBus::operationSlot(const bus::OperationContext<AccessConfig>& context) const
{
    if (context.runtime.mode == bus::OperationMode::Tx) {
        return &_tx_operation_slot;
    }
    if (context.runtime.mode == bus::OperationMode::Rx) {
        return &_rx_operation_slot;
    }
    return nullptr;
}

bus::IAccessor* IBus::operationOwner(bus::OperationContext<AccessConfig>& context)
{
    return &bus::OperationSlot::contextOwner(context);
}

result_t<void> IBus::beginOperation(bus::OperationContext<AccessConfig>& context)
{
    if (!supportsAudioFormat(context.config)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (!context.config.ioWaitsRepresentable()) return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);

    auto* slot = operationSlot(context);
    bus::IAccessor* owner =
        context.runtime.mode == bus::OperationMode::Tx   ? _tx_lock_owner.load(std::memory_order_relaxed)
        : context.runtime.mode == bus::OperationMode::Rx ? _rx_lock_owner.load(std::memory_order_relaxed)
                                                         : nullptr;
    if (slot == nullptr || owner == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto registered = slot->registerContext(context, this, owner);
    if (!registered.has_value()) {
        return registered;
    }
    auto begun = beginOperationBackend(context);
    if (!begun.has_value()) {
        slot->invalidate(context);
    }
    return begun;
}

result_t<void> IBus::endOperation(bus::OperationContext<AccessConfig>& context)
{
    const auto registered_mode = bus::OperationSlot::registeredMode(context);
    bus::OperationSlot* slot   = registered_mode == bus::OperationMode::Tx   ? &_tx_operation_slot
                                 : registered_mode == bus::OperationMode::Rx ? &_rx_operation_slot
                                                                             : nullptr;
    bus::IAccessor* live_owner = slot == &_tx_operation_slot   ? _tx_lock_owner.load(std::memory_order_relaxed)
                                 : slot == &_rx_operation_slot ? _rx_lock_owner.load(std::memory_order_relaxed)
                                                               : nullptr;
    if (slot == nullptr || !slot->valid(context, this, live_owner)) {
        if (slot != nullptr) {
            if (slot->restoreRegisteredRuntime(context, this, live_owner)) {
                (void)endOperationBackend(context);
            }
            slot->invalidate(context);
        }
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto ended = endOperationBackend(context);
    slot->invalidate(context);
    return ended;
}

result_t<size_t> IBus::write(bus::OperationContext<AccessConfig>& context, data::Source* src, size_t len)
{
    context.runtime.beginTransfer();
    if (!_tx_operation_slot.valid(context, this, _tx_lock_owner.load(std::memory_order_relaxed))) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto result = writeBackend(context, src, len);
    if (result.has_value()) {
        context.runtime.transfer_progress = result.value();
    }
    return result;
}

result_t<size_t> IBus::writableBytes(bus::OperationContext<AccessConfig>& context)
{
    if (!_tx_operation_slot.valid(context, this, _tx_lock_owner.load(std::memory_order_relaxed))) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    return writableBytesBackend(context);
}

result_t<size_t> IBus::read(bus::OperationContext<AccessConfig>& context, data::Sink* dst, size_t len)
{
    context.runtime.beginTransfer();
    if (!_rx_operation_slot.valid(context, this, _rx_lock_owner.load(std::memory_order_relaxed))) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto result = readBackend(context, dst, len);
    if (result.has_value()) {
        context.runtime.transfer_progress = result.value();
    }
    return result;
}

result_t<bus::TransferTotals> IBus::transfer(bus::OperationContext<AccessConfig>& tx_context,
                                             bus::OperationContext<AccessConfig>& rx_context, data::Source* src,
                                             size_t tx_len, data::Sink* dst, size_t rx_len)
{
    tx_context.runtime.beginTransfer();
    rx_context.runtime.beginTransfer();
    if (!_tx_operation_slot.valid(tx_context, this, _tx_lock_owner.load(std::memory_order_relaxed)) ||
        !_rx_operation_slot.valid(rx_context, this, _rx_lock_owner.load(std::memory_order_relaxed))) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto result = transferBackend(tx_context, rx_context, src, tx_len, dst, rx_len);
    if (result.has_value()) {
        tx_context.runtime.transfer_progress = result->tx;
        rx_context.runtime.transfer_progress = result->rx;
    }
    return result;
}

result_t<size_t> IBus::readableBytes(bus::OperationContext<AccessConfig>& context)
{
    if (!_rx_operation_slot.valid(context, this, _rx_lock_owner.load(std::memory_order_relaxed))) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    return readableBytesBackend(context);
}

result_t<void> IBus::beginOperationBackend(bus::OperationContext<AccessConfig>& context)
{
    (void)context;
    return {};
}

result_t<void> IBus::endOperationBackend(bus::OperationContext<AccessConfig>& context)
{
    (void)context;
    return {};
}

result_t<size_t> IBus::writeBackend(bus::OperationContext<AccessConfig>& context, data::Source* src, size_t len)
{
    (void)context;
    (void)src;
    (void)len;
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
}

result_t<size_t> IBus::writableBytesBackend(bus::OperationContext<AccessConfig>& context)
{
    (void)context;
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
}

result_t<size_t> IBus::readBackend(bus::OperationContext<AccessConfig>& context, data::Sink* dst, size_t len)
{
    (void)context;
    (void)dst;
    (void)len;
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
}

result_t<bus::TransferTotals> IBus::transferBackend(bus::OperationContext<AccessConfig>& tx_context,
                                                    bus::OperationContext<AccessConfig>& rx_context, data::Source* src,
                                                    size_t tx_len, data::Sink* dst, size_t rx_len)
{
    bus::TransferTotals totals{};
    auto written = writeBackend(tx_context, src, tx_len);
    if (!written.has_value()) {
        return lhal::v2::make_unexpected(written.error());
    }
    totals.tx                            = written.value();
    tx_context.runtime.transfer_progress = written.value();
    auto read_result                     = readBackend(rx_context, dst, rx_len);
    if (!read_result.has_value()) {
        return lhal::v2::make_unexpected(read_result.error());
    }
    totals.rx = read_result.value();
    return totals;
}

result_t<size_t> IBus::readableBytesBackend(bus::OperationContext<AccessConfig>& context)
{
    (void)context;
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
}

result_t<void> IBus::acquireAccessLock(bus::IAccessor& owner, uint32_t timeout_ms)
{
    return lockChannel(owner, Channel::TxRx, timeout_ms);
}

result_t<void> IBus::releaseAccessLock(bus::IAccessor& owner)
{
    return unlockChannel(owner, Channel::TxRx);
}

bool IBus::channelOwnedByCurrentTask(Channel ch) const
{
    const auto task = runtime::currentTaskId();
    return task != nullptr && ((hasChannel(ch, Channel::Tx) && _tx_lock_task.load(std::memory_order_acquire) == task) ||
                               (hasChannel(ch, Channel::Rx) && _rx_lock_task.load(std::memory_order_acquire) == task));
}

result_t<void> IBus::lockChannel(bus::IAccessor& owner, Channel ch, uint32_t timeout_ms)
{
    if (!hasChannel(ch, Channel::Tx) && !hasChannel(ch, Channel::Rx)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (!accessLifecycleOpen()) {
        return lhal::v2::make_unexpected(error::error_t::CLOSED);
    }

    if (channelOwnedByCurrentTask(ch)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    const uint32_t start = runtime::millis();
    if (hasChannel(ch, Channel::Tx)) {
        auto locked = _tx_mutex.lock(timeout_ms);
        if (!locked.has_value()) {
            if (!accessLifecycleOpen()) {
                return lhal::v2::make_unexpected(error::error_t::CLOSED);
            }
            return lhal::v2::make_unexpected(locked.error());
        }
    }
    if (hasChannel(ch, Channel::Rx)) {
        // The composite (txrx) lock spends what is left of the budget on the
        // second channel, so the call as a whole honours timeout_ms (an
        // infinite budget stays infinite).
        uint32_t remaining = timeout_ms;
        if (timeout_ms != 0 && timeout_ms != types::TIMEOUT_FOREVER) {
            const uint32_t elapsed = runtime::millis() - start;
            remaining              = (elapsed < timeout_ms) ? (timeout_ms - elapsed) : 0;
        }
        auto locked = _rx_mutex.lock(remaining);
        if (!locked.has_value()) {
            if (hasChannel(ch, Channel::Tx)) {
                auto rolled_back = _tx_mutex.unlock();
                if (!rolled_back.has_value()) {
                    markAccessBroken();
                }
            }
            if (!accessLifecycleOpen()) {
                return lhal::v2::make_unexpected(error::error_t::CLOSED);
            }
            return lhal::v2::make_unexpected(locked.error());
        }
    }
    if (!accessLifecycleOpen()) {
        error::error_t cleanup_error = error::error_t::OK;
        if (hasChannel(ch, Channel::Rx)) {
            auto unlocked = _rx_mutex.unlock();
            if (!unlocked.has_value()) {
                cleanup_error = unlocked.error();
            }
        }
        if (hasChannel(ch, Channel::Tx)) {
            auto unlocked = _tx_mutex.unlock();
            if (!unlocked.has_value() && cleanup_error == error::error_t::OK) {
                cleanup_error = unlocked.error();
            }
        }
        if (cleanup_error != error::error_t::OK) {
            markAccessBroken();
        }
        return lhal::v2::make_unexpected(error::error_t::CLOSED);
    }
    if (hasChannel(ch, Channel::Tx)) {
        _tx_lock_owner.store(&owner, std::memory_order_relaxed);
        _tx_lock_task.store(runtime::currentTaskId(), std::memory_order_relaxed);
    }
    if (hasChannel(ch, Channel::Rx)) {
        _rx_lock_owner.store(&owner, std::memory_order_relaxed);
        _rx_lock_task.store(runtime::currentTaskId(), std::memory_order_relaxed);
    }
    return {};
}

result_t<void> IBus::tryAcquireCloseBarrier(void)
{
    const void* current = runtime::currentTaskId();
    if (current != nullptr && (_tx_lock_task.load(std::memory_order_relaxed) == current ||
                               _rx_lock_task.load(std::memory_order_relaxed) == current)) {
        return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    }
    auto tx_locked = _tx_mutex.lock(0);
    if (!tx_locked.has_value()) {
        return lhal::v2::make_unexpected(tx_locked.error());
    }
    auto rx_locked = _rx_mutex.lock(0);
    if (!rx_locked.has_value()) {
        auto rolled_back = _tx_mutex.unlock();
        if (!rolled_back.has_value()) {
            quarantineLifecycleAfterPartialTeardown();
            return lhal::v2::make_unexpected(rolled_back.error());
        }
        return lhal::v2::make_unexpected(rx_locked.error());
    }
    return {};
}

result_t<void> IBus::releaseCloseBarrier(void)
{
    auto rx_unlocked = _rx_mutex.unlock();
    auto tx_unlocked = _tx_mutex.unlock();
    if (!rx_unlocked.has_value()) {
        return lhal::v2::make_unexpected(rx_unlocked.error());
    }
    return tx_unlocked;
}

result_t<void> IBus::unlockChannel(bus::IAccessor& owner, Channel ch)
{
    if (!hasChannel(ch, Channel::Tx) && !hasChannel(ch, Channel::Rx)) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (hasChannel(ch, Channel::Tx) && _tx_lock_owner.load(std::memory_order_relaxed) != &owner) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (hasChannel(ch, Channel::Rx) && _rx_lock_owner.load(std::memory_order_relaxed) != &owner) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }

    error::error_t first_error = error::error_t::OK;
    if (hasChannel(ch, Channel::Tx)) {
        _tx_lock_owner.store(nullptr, std::memory_order_relaxed);  // cleared while the mutex is still held
        _tx_lock_task.store(nullptr, std::memory_order_relaxed);
        auto unlocked = _tx_mutex.unlock();
        if (!unlocked.has_value()) {
            first_error = unlocked.error();
        }
    }
    if (hasChannel(ch, Channel::Rx)) {
        _rx_lock_owner.store(nullptr, std::memory_order_relaxed);
        _rx_lock_task.store(nullptr, std::memory_order_relaxed);
        auto unlocked = _rx_mutex.unlock();
        if (!unlocked.has_value() && first_error == error::error_t::OK) {
            first_error = unlocked.error();
        }
    }
    if (first_error != error::error_t::OK) {
        markAccessBroken();
        return lhal::v2::make_unexpected(first_error);
    }
    return {};
}

}  // namespace lhal::v2::i2s

#endif
