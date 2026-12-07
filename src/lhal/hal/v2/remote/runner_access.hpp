// SPDX-License-Identifier: MIT
#ifndef LHAL_REMOTE_RUNNER_ACCESS_HPP_
#define LHAL_REMOTE_RUNNER_ACCESS_HPP_

#include "../bytecode/bytecode.hpp"

namespace lhal::v2::remote::detail {

/*! @brief Internal access to BytecodeRunner seams used by the remote implementation and its focused tests. */
class RunnerAccess {
public:
    using Runner               = bytecode::BytecodeRunner;
    using StreamTransferDesc   = Runner::StreamTransferDesc;
    using bus_create_fn_t      = Runner::bus_create_fn_t;
    using bus_caps_encode_fn_t = Runner::bus_caps_encode_fn_t;
    using stream_transfer_fn_t = Runner::stream_transfer_fn_t;
    using gpio_subscribe_fn_t  = Runner::gpio_subscribe_fn_t;
    using gpio_mode_fn_t       = Runner::gpio_mode_fn_t;
    using gpio_allowlist_fn_t  = Runner::gpio_allowlist_fn_t;

    static void setGpioSubscribeHandler(Runner& runner, gpio_subscribe_fn_t fn, void* ctx)
    {
        runner.setGpioSubscribeHandler(fn, ctx);
    }
    static void setGpioModeHandler(Runner& runner, gpio_mode_fn_t fn, void* ctx)
    {
        runner.setGpioModeHandler(fn, ctx);
    }
    static void setBusCreateHandler(Runner& runner, bus_create_fn_t fn, void* ctx)
    {
        runner.setBusCreateHandler(fn, ctx);
    }
    static void setBusCapabilitiesEncoder(Runner& runner, bus_caps_encode_fn_t fn, void* ctx)
    {
        runner.setBusCapabilitiesEncoder(fn, ctx);
    }
    static void setStreamTransferHandler(Runner& runner, stream_transfer_fn_t fn, void* ctx)
    {
        runner.setStreamTransferHandler(fn, ctx);
    }
    static void setGpioAllowlistHandler(Runner& runner, gpio_allowlist_fn_t fn, void* ctx)
    {
        runner.setGpioAllowlistHandler(fn, ctx);
    }
    static void setRequestWait(Runner& runner, bus::Wait wait)
    {
        runner.setRequestWait(wait);
    }
    static void setIntervalCap(Runner& runner, bus::WaitFor cap)
    {
        runner.setIntervalCap(cap);
    }
    static void borrowBindingsFrom(Runner& runner, const Runner& primary)
    {
        runner.borrowBindingsFrom(primary);
    }
    static bool hasBinding(const Runner& runner, types::bus_kind_t kind, uint8_t bus_id)
    {
        return runner.hasBinding(kind, bus_id);
    }
    static result_t<bus::BusCapabilities> busCapabilities(const Runner& runner, types::bus_kind_t kind, uint8_t bus_id)
    {
        return runner.busCapabilities(kind, bus_id);
    }
    static bus::TransferResult<void> executionOutcome(const Runner& runner, error::error_t status)
    {
        return runner.executionOutcome(status);
    }
    static int findBindingSlot(const Runner& runner, types::bus_kind_t kind, uint8_t bus_id)
    {
        return runner.findBindingSlot(kind, bus_id);
    }
    static uint32_t sharingSlotMask(const Runner& runner, types::bus_kind_t kind, uint8_t bus_id)
    {
        return runner.sharingSlotMask(kind, bus_id);
    }
    static result_t<void> streamTransferChunk(Runner& runner, types::bus_kind_t kind, uint8_t bus_id,
                                              data::ConstDataSpan meta, data::ConstDataSpan src, data::DataSpan dst,
                                              size_t& actual_tx_len, size_t& actual_rx_len,
                                              const bus::Wait* continuation_wait = nullptr, bool wait_immediate = false)
    {
        return runner.streamTransferChunk(kind, bus_id, meta, src, dst, actual_tx_len, actual_rx_len, continuation_wait,
                                          wait_immediate);
    }
    static result_t<void> i2sWriteNonBlockingChunk(Runner& runner, uint8_t bus_id, data::ConstDataSpan src,
                                                   size_t& actual_tx_len, const bus::Wait* continuation_wait = nullptr,
                                                   bool wait_immediate = false)
    {
        return runner.i2sWriteNonBlockingChunk(bus_id, src, actual_tx_len, continuation_wait, wait_immediate);
    }
    static result_t<void> writeResponse(Runner& runner, data::Sink& dst, error::error_t status)
    {
        return runner.writeResponse(dst, status);
    }
};

}  // namespace lhal::v2::remote::detail

#endif
