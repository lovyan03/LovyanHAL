// SPDX-License-Identifier: MIT
#ifndef LHAL_REMOTE_SERVER_HPP_
#define LHAL_REMOTE_SERVER_HPP_

#include "../data/mux.hpp"
#include "./remote.hpp"
#include "./stream_receive_source.hpp"

namespace lhal::v2::remote {

// ---- device side ------------------------------------------------------------

/*!
  @brief Passive remote endpoint: executes request scripts, builds replies.

  The Server owns a BytecodeRunner; `registerI2C` / `registerSPI` /
  `registerUART` / `setGPIOGroup` forward to it and record the entry for
  the `hello` capability list. Registration doubles as the allowlist —
  nothing else is reachable from the wire. To expose GPIO selectively,
  register a dedicated GPIOGroup holding only the pins to publish (see
  spec/design/remote.md §safety boundary).

  Execution policy (spec §server execution model): scripts are executed
  only from complete, CHECK8-verified frames; before running, the script
  is scanned once. The server rejects excess DelayMs and explicit stream
  I/O waits with a response error. The request access-wait budget is capped
  at the server's interval limit. Once a transfer starts, its backend controls
  the time spent on I/O completion and stall detection.

  `response_scratch` (>= kMaxScriptSize) is caller-provided and holds
  one outgoing response record.
  Accessors registered with the Server and the decoder for a pending stream
  must outlive it. Destroy the Server on its service task so it can finish
  a pending Access before releasing that stream's source.
 */
class Server {
public:
    struct Config {
        uint32_t max_delay_ms = 50;  ///< Total DelayMs budget per script.
        uint32_t max_bus_timeout_ms =
            1000;  ///< Server interval cap and maximum configured I/O window, in milliseconds.
        /*!
          @brief Upper bound for a single `BusTransfer`'s wire-requested rx_len.

          The runner allocates rx_len bytes up front, and the LenVar field
          can spell a full u32 — without a cap one hostile/buggy message
          could exhaust the device's RAM. A response frame carries
          at most `kMaxTransferRx` bytes back; the default leaves headroom
          for larger discard reads while staying allocation-safe.
         */
        uint32_t max_transfer_rx = 4096;
        /*!
          @brief Upper bound for server-side buffering of a non-streamable I2C TX stream.

          Streamable backends (such as software I2C) pull directly from the receive
          source without buffering; non-streamable backends buffer up to the lesser
          of this ceiling and the backend's `MaxAtomicTxBytes` before issuing one
          atomic wire transaction.
         */
        uint32_t max_i2c_stream_tx = 4096;
    };

    explicit Server(data::DataSpan response_scratch)
        : _runner{memory::defaultAllocator()}, _allocator{&memory::defaultAllocator()}, _scratch{response_scratch}
    {
        initRunnerHooks();
        checkScratch();
    }
    Server(data::DataSpan response_scratch, const Config& config, memory::Allocator& alloc = memory::defaultAllocator())
        : _runner{alloc}, _allocator{&alloc}, _scratch{response_scratch}, _config{config}
    {
        initRunnerHooks();
        checkScratch();
    }
    ~Server();

    /*! @brief Return the server operator's maximum request access-wait interval. */
    bus::WaitFor accessWaitLimit() const
    {
        return bus::WaitFor::ms(_config.max_bus_timeout_ms);
    }

    lhal::v2::result_t<void> registerI2C(uint8_t bus_id, i2c::MasterAccessor& acc);
    /// Register a connection-local SPI accessor. Connections may share its bus.
    lhal::v2::result_t<void> registerSPI(uint8_t bus_id, spi::MasterAccessor& acc);
    lhal::v2::result_t<void> registerUART(uint8_t bus_id, uart::Accessor& acc);
    lhal::v2::result_t<void> registerUART(uint8_t bus_id, uart::TxAccessor& acc);
    lhal::v2::result_t<void> registerUART(uint8_t bus_id, uart::RxAccessor& acc);
    lhal::v2::result_t<void> registerI2S(uint8_t bus_id, i2s::Accessor& acc);
    lhal::v2::result_t<void> registerI2S(uint8_t bus_id, i2s::TxAccessor& acc);
    lhal::v2::result_t<void> registerI2S(uint8_t bus_id, i2s::RxAccessor& acc);
    lhal::v2::result_t<void> registerPDM(uint8_t bus_id, pdm::RxAccessor& acc);
    void setGPIOGroup(gpio::GPIOGroup& group)
    {
        _runner.setGPIOGroup(group);
        _gpio_group = &group;
        _has_gpio   = true;
    }

    /*! @brief The GPIOGroup registered via `setGPIOGroup`, or nullptr if none is. */
    gpio::GPIOGroup* gpioGroup() const
    {
        return _has_gpio ? _gpio_group : nullptr;
    }

    /*! @brief Number of statically registered bus capabilities (for HelloResp). */
    size_t capabilityCount() const
    {
        return _cap_count;
    }

    /*! @brief The i-th registered bus capability (0 <= i < capabilityCount()). */
    Capabilities::BusEntry capabilityAt(size_t i) const
    {
        auto entry   = _caps[i];
        auto current = _runner.busCapabilities(entry.kind, entry.bus_id);
        if (current.has_value()) {
            entry.capabilities = current.value();
        }
        if (entry.kind == types::bus_kind_t::I2C) {
            auto maximum = _runner.i2cMaxStallLimit(entry.bus_id);
            entry.i2c_stall_limit.reset();
            if (maximum.has_value()) entry.i2c_stall_limit = *maximum;
        }
        return entry;
    }

    using bus_create_app_fn_t = lhal::v2::result_t<void> (*)(void* ctx, bool create, types::bus_kind_t kind,
                                                             uint8_t bus_id, data::ConstDataSpan pin_config);

    void setBusCreateHandler(bus_create_app_fn_t fn, void* ctx);

    /*! @brief Direct access to the underlying runner (delay fn injection, ...). */
    bytecode::BytecodeRunner& runner()
    {
        return _runner;
    }

    /*!
      @brief Level 1: execute one script and write the response record into `dst`.

      Returns the status the response reports (`OK` or the failing
      instruction's error). Sink errors while writing the response come
      back through the expected error path.
     */
    lhal::v2::result_t<lhal::v2::error::error_t> processScript(data::ConstDataSpan script, data::Sink& dst);
    lhal::v2::result_t<lhal::v2::error::error_t> processScript(data::ConstDataSpan script, data::Sink& dst,
                                                               bus::Wait request_wait);
    lhal::v2::result_t<lhal::v2::error::error_t> processScript(data::ConstDataSpan script, data::Sink& dst,
                                                               bus::Wait request_wait, uint64_t request_received_us);
    lhal::v2::result_t<lhal::v2::error::error_t> processScriptConcurrent(data::ConstDataSpan script, data::Sink& dst);
    lhal::v2::result_t<lhal::v2::error::error_t> processScriptConcurrent(data::ConstDataSpan script, data::Sink& dst,
                                                                         bus::Wait request_wait);
    lhal::v2::result_t<lhal::v2::error::error_t> processScriptConcurrent(data::ConstDataSpan script, data::Sink& dst,
                                                                         bus::Wait request_wait,
                                                                         uint64_t request_received_us);
    // Exclusive lock waiting for all concurrent worker executions to drain.
    // Used by wire-thread synchronous paths (stream/GPIO/poll/reset) so they
    // never race with concurrent workers borrowing bus bindings.
    result_t<void> lockExclusive();
    void unlockExclusive();
    static bool scriptUsesStream(data::ConstDataSpan script);
    static bool scriptRequiresWireSync(data::ConstDataSpan script);
    bool shouldRunOnWireThread(data::ConstDataSpan script) const;
    /*! @brief FIFO order key (canonical sharing-slot index + 1, 0 = unordered) for worker dispatch. */
    uint32_t scriptOrderKey(data::ConstDataSpan script) const;
    void beginFrameRequest(uint8_t seq, data::MuxFrameEncoder& enc, data::MuxFrameDecoder& dec);
    void endFrameRequest();
    static constexpr size_t kMaxPendingStreams = 3;

    bool responseDeferred() const
    {
        return _defer_current_response;
    }
    bool hasPendingStreams() const
    {
        for (size_t i = 0; i < kMaxPendingStreams; ++i) {
            if (_pending_streams[i].active) return true;
        }
        return false;
    }
    bool hasCompletedDeferredSeq() const
    {
        return _completed_deferred_count != 0;
    }
    bool takeCompletedDeferredSeq(uint8_t& out_seq)
    {
        if (_completed_deferred_count == 0) {
            return false;
        }
        out_seq = _completed_deferred_seqs[0];
        for (size_t i = 1; i < _completed_deferred_count; ++i) {
            _completed_deferred_seqs[i - 1] = _completed_deferred_seqs[i];
        }
        --_completed_deferred_count;
        return true;
    }
    void abortPendingStream();
    void setPendingStreamTimeout(uint32_t ms)
    {
        _pending_stream_timeout_ms = ms;
    }
    lhal::v2::result_t<void> poll(data::MuxFrameEncoder& enc, uint32_t now_ms);

private:
    friend struct RemoteServerHandler;
    friend struct ServerBusPool;

    struct PendingStreamTransfer {
        enum class Mode : uint8_t { Chunked, SpiStream, I2cStream, I2cBuffered };

        bool active                = false;
        Mode mode                  = Mode::Chunked;
        uint8_t seq                = 0;
        types::bus_kind_t kind     = types::bus_kind_t::Unknown;
        uint8_t bus_id             = 0;
        uint8_t stream_id          = 0;
        uint32_t tx_len            = 0;
        uint32_t rx_len            = 0;
        uint8_t meta[255]          = {};
        size_t meta_size           = 0;
        size_t script_offset       = 0;
        data::Source* rx_src       = nullptr;
        data::MuxFrameDecoder* dec = nullptr;
        std::optional<detail::StreamReceiveSource> receive_source;
        spi::MasterAccessor* spi_accessor = nullptr;
        i2c::MasterAccessor* i2c_accessor = nullptr;
        bool owns_access                  = false;
        uint8_t* buffered_tx              = nullptr;
        size_t buffered_tx_size           = 0;
        bus::OperationRuntime admission_runtime{};
        bool has_admission_receipt        = false;
        bool admission_wait_immediate     = false;
        size_t tx_consumed                = 0;
        size_t rx_produced                = 0;
        size_t spi_handed_over            = 0;
        uint32_t last_progress_ms         = 0;
        bus::Wait i2s_write_timeout       = bus::WaitForever{};
        uint32_t i2s_stall_start_ms       = 0;
        bool has_i2s_stall_start          = false;
        bool response_pending             = false;
        bool draining                     = false;
        bus::TransferResult<void> outcome = bus::TransferResult<void>::success(bus::EndState::NotRun);
        bool has_progress_time            = false;
        lhal::v2::error::error_t status   = lhal::v2::error::error_t::OK;
    };

    struct ExecOutcome {
        lhal::v2::error::error_t status = lhal::v2::error::error_t::OK;
        size_t offset                   = 0;      // offending offset when prescan rejected
        bool ran                        = false;  // runner.run() was invoked (slots/offset are its own)
    };

    void initRunnerHooks();
    static lhal::v2::result_t<void> busCreateThunk(void* ctx, bool create, types::bus_kind_t kind, uint8_t bus_id,
                                                   data::ConstDataSpan pin_config);
    lhal::v2::result_t<void> handleBusCreate(bool create, types::bus_kind_t kind, uint8_t bus_id,
                                             data::ConstDataSpan pin_config);

    static lhal::v2::result_t<void> gpioAllowlistThunk(void* ctx, const types::gpio_number_t* pins, size_t count);
    lhal::v2::result_t<void> handleGpioAllowlist(const types::gpio_number_t* pins, size_t count);
    static lhal::v2::result_t<void> streamTransferThunk(void* ctx,
                                                        const bytecode::BytecodeRunner::StreamTransferDesc& desc);
    lhal::v2::result_t<void> handleStreamTransfer(const bytecode::BytecodeRunner::StreamTransferDesc& desc);
    uint32_t i2cBufferedTxLimit(uint8_t bus_id) const;
    void releasePendingBuffer(PendingStreamTransfer& stream);
    void cancelPendingSpiInput(PendingStreamTransfer& stream);
    void finishPendingSpi(PendingStreamTransfer& stream, error::error_t status,
                          error::error_t drain_error = error::error_t::OK);
    void finishPendingI2c(PendingStreamTransfer& stream, error::error_t status);
    result_t<void> completePendingStream(PendingStreamTransfer& stream, data::MuxFrameEncoder& enc,
                                         error::error_t status, error::error_t drain_error = error::error_t::OK);
    lhal::v2::result_t<void> flushPendingStreamResponse(PendingStreamTransfer& stream, data::MuxFrameEncoder& enc);
    void abortPendingStreamSlot(PendingStreamTransfer& stream);
    lhal::v2::result_t<void> pollPendingStreamSlot(PendingStreamTransfer& stream, data::MuxFrameEncoder& enc,
                                                   uint32_t now_ms, bool multiple_active);
    lhal::v2::result_t<void> writeDeferredResponse(data::MuxFrameEncoder& enc, const PendingStreamTransfer& stream);
    static data::ConstDataSpan pendingMeta(const PendingStreamTransfer& stream)
    {
        return data::ConstDataSpan{stream.meta, stream.meta_size};
    }

    ExecOutcome execute(data::ConstDataSpan script, bus::Wait request_wait, uint64_t request_received_us);
    lhal::v2::error::error_t prescan(data::ConstDataSpan script, size_t& offset) const;
    lhal::v2::result_t<void> recordCapability(types::bus_kind_t kind, uint8_t bus_id);
    void removeCapability(types::bus_kind_t kind, uint8_t bus_id);

    // Enforce the `response_scratch` contract (>= kMaxScriptSize bytes).
    // Crash in debug; in release degrade to an empty span, which every
    // message-building path refuses — the server goes inert instead of
    // writing out of bounds.
    void checkScratch();

    bytecode::BytecodeRunner _runner;
    memory::Allocator* _allocator = &memory::defaultAllocator();
    data::DataSpan _scratch;
    Config _config;

    Capabilities::BusEntry _caps[Capabilities::kMaxEntries];
    size_t _cap_count = 0;
    bool _has_gpio    = false;

    bus_create_app_fn_t _bus_create_app_fn = nullptr;
    void* _bus_create_app_ctx              = nullptr;
    gpio::GPIOGroup* _gpio_group           = nullptr;
    PendingStreamTransfer _pending_streams[kMaxPendingStreams];
    uint8_t _completed_deferred_seqs[kMaxPendingStreams] = {};
    size_t _completed_deferred_count                     = 0;
    size_t _last_deferred_slot                           = kMaxPendingStreams;
    size_t _pending_poll_cursor                          = 0;
    uint32_t _pending_stream_timeout_ms                  = 5000;
    runtime::Mutex _server_mutex;
    std::atomic<uint32_t> _active_concurrent_execs{0};
    std::atomic<uint32_t> _exclusive_waiters{0};
    runtime::Mutex _bus_slot_mutexes[bytecode::BytecodeRunner::kMaxBindingSlots];
    data::MuxFrameEncoder* _current_enc = nullptr;
    data::MuxFrameDecoder* _current_dec = nullptr;
    uint8_t _current_seq                = 0;
    bool _in_frame_request              = false;
    bool _defer_current_response        = false;
};

}  // namespace lhal::v2::remote

#endif  // LHAL_REMOTE_SERVER_HPP_
