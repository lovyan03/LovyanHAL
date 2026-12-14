// SPDX-License-Identifier: MIT
// =============================================================================
// LovyanHAL — RemoteTest
//
// Automated test flow for the mux protocol over serial. Connects to a
// device running RemoteServer firmware, exercises hello/ping, I2C bus
// scan, and SPI full-duplex data channel echo.
//
// Build & run:
//   pio run -e RemoteTest_host
//   .pio/build/RemoteTest_host/program [port] [baud]
//     port:  serial device path (default: auto-discover)
//     baud:  baud rate (default: 3000000 for espidf device)
// =============================================================================

#if !defined(ARDUINO)

#include <LovyanHAL_remote.hpp>
#include <lhal/v2/variants/frameworks/remote/detail_helpers.hpp>
#include <lhal/v2/variants/frameworks/posix/hal/remote/wire_dump.hpp>

#include <new>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

namespace lhal_ns      = lhal::v2;
namespace posix_uart   = lhal::v2::variants::frameworks::posix::hal::uart;
namespace posix_tcp    = lhal::v2::variants::frameworks::posix::hal::tcp;
namespace posix_remote = lhal::v2::variants::frameworks::posix::hal::remote;

// ---------------------------------------------------------------------------
// Serial port connection (mux hello instead of v2 frame hello)
// ---------------------------------------------------------------------------
namespace {

void printError(const char* label, lhal::v2::error::error_t error)
{
    ::fprintf(stderr, "%s: %s\n", label, lhal::v2::error::toString(error));
}

struct MuxHostEndpoint {
    lhal::v2::uart::Bus_posix bus;
    lhal::v2::uart::AccessConfig uart_cfg{};
    lhal::v2::uart::RxAccessor rx;
    lhal::v2::uart::TxAccessor tx;
    // TCP transport (used when the port string starts with "tcp:").
    posix_tcp::TcpStream tcp_stream;
    bool is_tcp = false;
    // Per-request response timeout override; 0 keeps the session default.
    // Stored here because bindEndpoint() reconstructs the session (and its
    // config) on every connect.
    uint32_t response_timeout_ms = 0;

    uint8_t rx_scratch[4096];
    uint8_t tx_scratch[4096];
    // HelloResp caps: [proto_ver][flags][bus_count].
    uint8_t proto_ver  = 0;
    uint8_t caps_flags = 0;
    uint8_t bus_count  = 0;
    lhal::v2::remote::Capabilities capabilities;

    // LHAL_WIRE_DUMP capture taps, one pair per transport. Pass-through when
    // the env var is unset.
    posix_remote::WireDump* wire_dump = posix_remote::WireDump::fromEnv();
    posix_remote::WireDumpWriter dump_uart_rx{wire_dump, "uart", '<'};
    posix_remote::WireDumpWriter dump_uart_tx{wire_dump, "uart", '>'};
    posix_remote::WireDumpWriter dump_tcp_rx{wire_dump, "tcp", '<'};
    posix_remote::WireDumpWriter dump_tcp_tx{wire_dump, "tcp", '>'};
    lhal::v2::data::TapReader tap_rx{rx, &dump_uart_rx};
    lhal::v2::data::TapWriter tap_tx{tx, &dump_uart_tx};
    lhal::v2::data::TapReader tap_tcp_rx{tcp_stream, &dump_tcp_rx};
    lhal::v2::data::TapWriter tap_tcp_tx{tcp_stream, &dump_tcp_tx};

    // Wire source/sink are reconstructed in connect() to bind to whichever
    // transport (serial accessors or the TCP stream) is active.
    lhal::v2::data::StreamSource wire_src{tap_rx, lhal::v2::data::DataSpan{rx_scratch, sizeof(rx_scratch)}};
    lhal::v2::data::StreamSink wire_snk{tap_tx, lhal::v2::data::DataSpan{tx_scratch, sizeof(tx_scratch)}};
    lhal::v2::data::MuxFrameEncoder enc{lhal::v2::memory::defaultAllocator()};
    lhal::v2::data::MuxFrameDecoder dec{lhal::v2::memory::defaultAllocator()};
    lhal::v2::remote::RemoteSession sess{enc, dec, wire_src, wire_snk};
    lhal::v2::remote::RemoteSession* session = &sess;

    explicit MuxHostEndpoint(uint32_t baud) : uart_cfg(makeConfig(baud)), rx{bus, uart_cfg}, tx{bus, uart_cfg}
    {
    }

    static lhal::v2::uart::AccessConfig makeConfig(uint32_t baud)
    {
        auto cfg = lhal::v2::uart::AccessConfig{}
                       .setBaudRate(baud)
                       .setFirstByteTimeout(lhal::v2::bus::WaitFor::ms(2))
                       .setInterByteTimeout(lhal::v2::bus::WaitFor::ms(2))
                       .setWriteTimeout(lhal::v2::bus::WaitFor::ms(1000));
        return cfg;
    }

    bool connect(const char* port)
    {
        if (port != nullptr && ::strncmp(port, "tcp:", 4) == 0) {
            return connectTcp(port + 4);
        }
        return connectSerial(port);
    }

    // Connect over a serial device. `port` is a tty path.
    bool connectSerial(const char* port)
    {
        is_tcp           = false;
        auto initialized = bus.init(lhal::v2::uart::BusConfig{}, lhal::v2::native::managed(lhal::v2::uart::NativePath{port},
                                                                                     lhal::v2::uart::NativeOptions{4096}));
        if (!initialized.has_value()) {
            ::fprintf(stderr, "open %s failed: %d\n", port, static_cast<int>(initialized.error()));
            return false;
        }

        ::usleep(500 * 1000);
        (void)::tcflush(bus.nativeHandle(), TCIOFLUSH);

        bindEndpoint(tap_rx, tap_tx);
        return true;
    }

    // Connect over TCP. `hostport` is "<host>:<port>".
    bool connectTcp(const char* hostport)
    {
        is_tcp = true;
        char host[256];
        ::snprintf(host, sizeof(host), "%s", hostport);
        char* colon = ::strrchr(host, ':');
        if (colon == nullptr) {
            ::fprintf(stderr, "bad tcp endpoint %s (want host:port)\n", hostport);
            return false;
        }
        *colon         = '\0';
        uint16_t tport = static_cast<uint16_t>(::strtoul(colon + 1, nullptr, 10));

        auto err = tcp_stream.connect(host, tport);
        // Session pump paces itself; long first-byte waits just add latency.
        tcp_stream.read_timeout_ms = 1;
        if (err != lhal::v2::error::error_t::OK) {
            ::fprintf(stderr, "tcp connect %s:%u failed: %d\n", host, static_cast<unsigned>(tport),
                      static_cast<int>(err));
            return false;
        }

        bindEndpoint(tap_tcp_rx, tap_tcp_tx);
        return true;
    }

    void bindEndpoint(lhal::v2::data::StreamReader& reader, lhal::v2::data::StreamWriter& writer)
    {
        wire_src = lhal::v2::data::StreamSource{reader, lhal::v2::data::DataSpan{rx_scratch, sizeof(rx_scratch)}};
        wire_snk = lhal::v2::data::StreamSink{writer, lhal::v2::data::DataSpan{tx_scratch, sizeof(tx_scratch)}};

        enc.releaseAll();
        dec.releaseAll();
        // RemoteSession registers itself as the decoder's frame handler in
        // its constructor, so it must be reconstructed in place (assignment
        // from a temporary would leave the decoder pointing at the dead
        // temporary and every response would be dropped — hello timeout).
        sess.~RemoteSession();
        new (&sess) lhal::v2::remote::RemoteSession{enc, dec, wire_src, wire_snk};
        session = &sess;
        if (response_timeout_ms != 0) {
            auto scfg                = sess.getConfig();
            scfg.response_timeout_ms = response_timeout_ms;
            sess.setConfig(scfg);
        }
    }

    void close()
    {
        if (is_tcp) {
            (void)tcp_stream.close();
        } else {
            (void)bus.close();
        }
    }
};

uint64_t monotonicMs()
{
    timespec ts{};
    ::clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000u + static_cast<uint64_t>(ts.tv_nsec) / 1000000u;
}

// ---------------------------------------------------------------------------
// Auto-discover serial port (walk candidates, try mux hello)
// ---------------------------------------------------------------------------
bool autoDiscover(MuxHostEndpoint& host, char* found_path, size_t cap)
{
    posix_uart::SerialPortInfo ports[8];
    size_t n = posix_uart::listSerialPorts(ports, sizeof(ports) / sizeof(ports[0]));
    for (size_t i = 0; i < n; ++i) {
        if (ports[i].rank > 1) {
            continue;
        }
        ::printf("trying %s ...\n", ports[i].path);
        if (!host.connect(ports[i].path)) {
            continue;
        }
        auto r = host.session->hello();
        if (r.has_value()) {
            ::snprintf(found_path, cap, "%s", ports[i].path);
            return true;
        }
        (void)host.bus.close();
    }
    return false;
}

// ---------------------------------------------------------------------------
// Test: GPIO read via bytecode
// ---------------------------------------------------------------------------
void testPortRead(MuxHostEndpoint& host, int slot, int port_index)
{
    ::printf("\n--- Port Read (slot %d, port %d) ---\n", slot, port_index);
    uint8_t script_buf[32];
    lhal::v2::data::MemorySink script_sink(script_buf, sizeof(script_buf));
    lhal::v2::bytecode::BytecodeEncoder enc{script_sink};
    (void)enc.gpioPortRead(0, static_cast<lhal::v2::types::gpio_slot_t>(slot), static_cast<uint8_t>(port_index));
    (void)enc.end();

    auto r = host.session->request({script_buf, script_sink.written()});
    if (!r.has_value()) {
        ::printf("  request failed: %d\n", static_cast<int>(r.error()));
        return;
    }
    auto resp = host.session->lastResponse();
    if (resp.size == 0) {
        ::printf("  empty response\n");
        return;
    }
    lhal::v2::remote::ResponseDecoder runner;
    auto run_r = runner.decode(resp);
    if (!run_r.has_value() || !runner.statusReported()) {
        ::printf("  decode failed\n");
        return;
    }
    if (runner.reportedStatus() != lhal::v2::error::error_t::OK) {
        ::printf("  error: %d\n", static_cast<int>(runner.reportedStatus()));
        return;
    }
    auto stored = runner.storedData(0);
    if (stored.size >= 4) {
        uint32_t val = static_cast<uint32_t>(stored.data[0]) | (static_cast<uint32_t>(stored.data[1]) << 8) |
                       (static_cast<uint32_t>(stored.data[2]) << 16) | (static_cast<uint32_t>(stored.data[3]) << 24);
        ::printf("  Port[%d][%d] = 0x%08X  (", slot, port_index, val);
        for (int b = 31; b >= 0; --b) {
            ::putchar((val & (1u << b)) ? '1' : '0');
            if (b > 0 && (b % 8) == 0) {
                ::putchar('_');
            }
        }
        ::printf(")\n");
    } else {
        ::printf("  no data in store\n");
    }
}

void testPortWrite(MuxHostEndpoint& host, int slot, int port_index, uint32_t set_mask, uint32_t clear_mask)
{
    ::printf("  Port[%d][%d] set=0x%08X clear=0x%08X\n", slot, port_index, set_mask, clear_mask);
    uint8_t script_buf[32];
    lhal::v2::data::MemorySink script_sink(script_buf, sizeof(script_buf));
    lhal::v2::bytecode::BytecodeEncoder enc{script_sink};
    (void)enc.gpioPortWrite(static_cast<lhal::v2::types::gpio_slot_t>(slot), static_cast<uint8_t>(port_index), set_mask,
                            clear_mask);
    (void)enc.end();

    auto r = host.session->request({script_buf, script_sink.written()});
    if (!r.has_value()) {
        ::printf("    request failed: %d\n", static_cast<int>(r.error()));
    }
}

void testGpioRead(MuxHostEndpoint& host, int pin)
{
    ::printf("\n--- GPIO Read (pin %d) ---\n", pin);
    uint8_t script_buf[32];
    lhal::v2::data::MemorySink script_sink(script_buf, sizeof(script_buf));
    lhal::v2::bytecode::BytecodeEncoder enc{script_sink};
    lhal::v2::types::gpio_number_t gnum = static_cast<lhal::v2::types::gpio_number_t>(pin);
    (void)enc.gpioRead(0, &gnum, 1);
    (void)enc.end();

    auto r = host.session->request({script_buf, script_sink.written()});
    if (!r.has_value()) {
        ::printf("  request failed: %d\n", static_cast<int>(r.error()));
        return;
    }
    auto resp = host.session->lastResponse();
    if (resp.size == 0) {
        ::printf("  empty response\n");
        return;
    }
    lhal::v2::remote::ResponseDecoder runner;
    auto run_r = runner.decode(resp);
    if (!run_r.has_value() || !runner.statusReported()) {
        ::printf("  decode failed\n");
        return;
    }
    if (runner.reportedStatus() != lhal::v2::error::error_t::OK) {
        ::printf("  error: %d\n", static_cast<int>(runner.reportedStatus()));
        return;
    }
    auto stored = runner.storedData(0);
    if (stored.size > 0) {
        bool level = (stored.data[0] & 1) != 0;
        ::printf("  GPIO %d = %s\n", pin, level ? "HIGH" : "LOW");
    } else {
        ::printf("  no data in store\n");
    }
}

// Returns 0 on success, otherwise the (negative) remote error code.
int testGpioWrite(MuxHostEndpoint& host, int pin, bool high)
{
    ::printf("  GPIO %d -> %s\n", pin, high ? "HIGH" : "LOW");
    uint8_t script_buf[32];
    lhal::v2::data::MemorySink script_sink(script_buf, sizeof(script_buf));
    lhal::v2::bytecode::BytecodeEncoder enc{script_sink};
    lhal::v2::types::gpio_number_t gnum = static_cast<lhal::v2::types::gpio_number_t>(pin);
    if (high) {
        (void)enc.gpioWriteHigh(&gnum, 1);
    } else {
        (void)enc.gpioWriteLow(&gnum, 1);
    }
    (void)enc.end();

    auto r = host.session->request({script_buf, script_sink.written()});
    if (!r.has_value()) {
        return static_cast<int>(r.error());
    }
    auto resp = host.session->lastResponse();
    lhal::v2::remote::ResponseDecoder runner;
    (void)runner.decode(resp);
    if (runner.statusReported() && runner.reportedStatus() != lhal::v2::error::error_t::OK) {
        return static_cast<int>(runner.reportedStatus());
    }
    return 0;
}

void testGpioSetMode(MuxHostEndpoint& host, int pin, lhal::v2::types::gpio_mode_t mode)
{
    uint8_t script_buf[32];
    lhal::v2::data::MemorySink script_sink(script_buf, sizeof(script_buf));
    lhal::v2::bytecode::BytecodeEncoder enc{script_sink};
    lhal::v2::types::gpio_number_t gnum = static_cast<lhal::v2::types::gpio_number_t>(pin);
    (void)enc.gpioSetMode(mode, &gnum, 1);
    (void)enc.end();
    (void)host.session->request({script_buf, script_sink.written()});
}

// ---------------------------------------------------------------------------
// Test: I2C bus scan via bytecode
// ---------------------------------------------------------------------------
void testI2cScan(MuxHostEndpoint& host, int bus_id)
{
    ::printf("\n--- I2C Bus Scan (bus_id=%d) ---\n", bus_id);
    int found = 0;

    for (uint16_t addr = 0x08; addr <= 0x77; ++addr) {
        uint8_t script_buf[64];
        lhal::v2::data::MemorySink script_sink(script_buf, sizeof(script_buf));
        lhal::v2::bytecode::BytecodeEncoder enc{script_sink};
        auto cfg     = lhal::v2::i2c::MasterAccessConfig{}.setAddress(addr);
        auto encoded = enc.configure(static_cast<uint8_t>(bus_id), cfg);

        lhal::v2::i2c::TransferDesc desc{};
        if (encoded.has_value()) encoded = enc.transfer(static_cast<uint8_t>(bus_id), desc, {nullptr, 0}, 0, 0);
        if (encoded.has_value()) encoded = enc.end();
        if (!encoded.has_value()) {
            ::printf("  bytecode encode failed: %d\n", static_cast<int>(encoded.error()));
            continue;
        }

        auto r = host.session->request({script_buf, script_sink.written()});
        if (r.has_value()) {
            auto resp = host.session->lastResponse();
            if (resp.size > 0) {
                lhal::v2::remote::ResponseDecoder runner;
                auto run_r = runner.decode(resp);
                if (run_r.has_value() && runner.statusReported() &&
                    runner.reportedStatus() == lhal::v2::error::error_t::OK) {
                    ::printf("  0x%02X: ACK\n", addr);
                    ++found;
                }
            }
        }
    }
    ::printf("  scan done: %d device(s)\n", found);
}

// ---------------------------------------------------------------------------
// Test: I2C register read (write reg addr, then read `len` bytes)
// ---------------------------------------------------------------------------
void testRegWrite(MuxHostEndpoint& host, int i2c_addr, int reg_addr, int value, int bus_id)
{
    ::printf("\n--- I2C Register Write (bus_id=%d) ---\n", bus_id);
    ::printf("  0x%02X reg 0x%02X <= 0x%02X:", i2c_addr, reg_addr, value);

    uint8_t script_buf[64];
    lhal::v2::data::MemorySink script_sink(script_buf, sizeof(script_buf));
    lhal::v2::bytecode::BytecodeEncoder enc{script_sink};
    auto cfg     = lhal::v2::i2c::MasterAccessConfig{}.setAddress(static_cast<uint16_t>(i2c_addr));
    auto encoded = enc.configure(static_cast<uint8_t>(bus_id), cfg);

    lhal::v2::i2c::TransferDesc desc{static_cast<uint8_t>(reg_addr)};
    uint8_t v = static_cast<uint8_t>(value);
    if (encoded.has_value()) encoded = enc.transfer(static_cast<uint8_t>(bus_id), desc, {&v, 1}, 0, 0);
    if (encoded.has_value()) encoded = enc.end();
    if (!encoded.has_value()) {
        ::printf("  bytecode encode failed: %d\n", static_cast<int>(encoded.error()));
        return;
    }

    auto r = host.session->request({script_buf, script_sink.written()});
    if (!r.has_value()) {
        ::printf(" ERR(%d)\n", static_cast<int>(r.error()));
        return;
    }
    auto chk = host.session->checkResponse();
    if (!chk.has_value()) {
        ::printf(" ERR(%d)\n", static_cast<int>(chk.error()));
        return;
    }
    ::printf(" OK\n");
}

void testRegRead(MuxHostEndpoint& host, int i2c_addr, int reg_addr, int len, int bus_id)
{
    ::printf("\n--- I2C Register Read (bus_id=%d) ---\n", bus_id);

    // Print the header first so callers (and smoke scripts) always see the
    // "0x.. reg 0x.. [N byte(s)]:" line; the byte values (or ERR markers)
    // follow on the same line.
    ::printf("  0x%02X reg 0x%02X [%d byte(s)]:", i2c_addr, reg_addr, len);

    uint8_t script_buf[64];
    lhal::v2::data::MemorySink script_sink(script_buf, sizeof(script_buf));
    lhal::v2::bytecode::BytecodeEncoder enc{script_sink};
    auto cfg     = lhal::v2::i2c::MasterAccessConfig{}.setAddress(static_cast<uint16_t>(i2c_addr));
    auto encoded = enc.configure(static_cast<uint8_t>(bus_id), cfg);

    lhal::v2::i2c::TransferDesc desc{static_cast<uint8_t>(reg_addr)};
    const size_t transfer_offset = script_sink.written();
    if (encoded.has_value())
        encoded = enc.transfer(static_cast<uint8_t>(bus_id), desc, {nullptr, 0}, static_cast<size_t>(len), 0);
    if (encoded.has_value()) encoded = enc.end();
    if (!encoded.has_value()) {
        ::printf("  bytecode encode failed: %d\n", static_cast<int>(encoded.error()));
        return;
    }

    const auto started_ms = monotonicMs();
    auto r                = host.session->request({script_buf, script_sink.written()});
    const auto elapsed_ms = static_cast<unsigned long long>(monotonicMs() - started_ms);
    if (!r.has_value()) {
        ::printf(" request failed (%d) elapsed_ms=%llu\n", static_cast<int>(r.error()), elapsed_ms);
        return;
    }

    auto resp = host.session->lastResponse();
    lhal::v2::remote::ResponseDecoder runner;
    auto run_r = runner.decode(resp);
    // Reserve ERR(...) for a status received from the device.
    if (resp.size == 0 || !run_r.has_value() || !runner.statusReported()) {
        ::printf(" invalid response elapsed_ms=%llu\n", elapsed_ms);
    } else if (runner.reportedStatus() != lhal::v2::error::error_t::OK) {
        const bool transfer_started = runner.reportedOffset() == transfer_offset && runner.outcomeReported() &&
                                      runner.reportedOutcome().ending() != lhal::v2::bus::EndState::NotRun;
        ::printf(" ERR(%d)%s elapsed_ms=%llu\n", static_cast<int>(runner.reportedStatus()),
                 transfer_started ? " transfer" : "", elapsed_ms);
    } else {
        auto stored = runner.storedData(0);
        for (size_t i = 0; i < stored.size; ++i) {
            ::printf(" 0x%02X", stored.data[i]);
        }
        ::printf(" elapsed_ms=%llu\n", elapsed_ms);
    }
}

// RemoteServer statically registers the SPI bus at this id (see RemoteServer.cpp BUS_ID_SPI).
constexpr uint8_t kSpiBusId = 2;

// ---------------------------------------------------------------------------
// Test: throughput of one full-duplex SPI transfer, measured using actual byte totals.
// ---------------------------------------------------------------------------
constexpr size_t kSpiTransferLimit = lhal::v2::remote::kMaxAtomicSPITx < lhal::v2::remote::kMaxTransferRx
                                         ? lhal::v2::remote::kMaxAtomicSPITx
                                         : lhal::v2::remote::kMaxTransferRx;

void testSpiTransfer(MuxHostEndpoint& host, size_t frame_size)
{
    if (frame_size == 0 || frame_size > kSpiTransferLimit) {
        ::printf("  size must be between 1 and %zu bytes\n", kSpiTransferLimit);
        return;
    }
    ::printf("\n--- SPI Transfer (%zu bytes) ---\n", frame_size);
    uint8_t tx_buf[kSpiTransferLimit];
    uint8_t rx_buf[kSpiTransferLimit];
    for (size_t i = 0; i < frame_size; ++i) {
        tx_buf[i] = static_cast<uint8_t>(i);
    }

    lhal::v2::spi::Bus_remote bus{*host.session, kSpiBusId};
    lhal::v2::spi::MasterAccessConfig cfg{};
    lhal::v2::spi::TransferDesc desc;
    lhal::v2::spi::MasterAccessor accessor{bus, cfg};
    lhal::v2::data::MemorySource src{tx_buf, frame_size};
    lhal::v2::data::MemorySink dst{rx_buf, frame_size};

    auto t0    = lhal::v2::runtime::millis();
    auto begun = accessor.beginAccess();
    if (!begun.has_value()) {
        ::printf("  transfer begin failed: %d\n", static_cast<int>(begun.error()));
        return;
    }
    auto r       = accessor.transfer(desc, &src, frame_size, &dst, frame_size);
    auto ended   = accessor.endAccess();
    auto elapsed = static_cast<uint32_t>(lhal::v2::runtime::millis()) - static_cast<uint32_t>(t0);
    if (!r.has_value()) {
        ::printf("  transfer failed: %d\n", static_cast<int>(r.error()));
        return;
    }
    if (!ended.has_value()) {
        printError("transfer cleanup", ended.error());
        return;
    }
    if (r->tx != frame_size || r->rx != frame_size) {
        ::printf("  incomplete transfer: TX %zu, RX %zu, expected %zu bytes each\n", r->tx, r->rx, frame_size);
        return;
    }
    const double kbps = elapsed > 0 ? (static_cast<double>(r->tx) * 8.0 / elapsed) : 0.0;
    ::printf("  TX %zu, RX %zu bytes in %u ms (%.1f kbps per direction)\n", r->tx, r->rx, elapsed, kbps);
}

// ---------------------------------------------------------------------------
// Test: dynamic I2C bus create + quick 0x34 probe
// ---------------------------------------------------------------------------
void testI2cCreate(MuxHostEndpoint& host, int scl, int sda, int bus_id)
{
    ::printf("\n--- BusCreate I2C (scl=%d sda=%d bus_id=%d) ---\n", scl, sda, bus_id);
    uint8_t pin[4];
    pin[0] = static_cast<uint8_t>(scl);
    pin[1] = static_cast<uint8_t>(scl >> 8);
    pin[2] = static_cast<uint8_t>(sda);
    pin[3] = static_cast<uint8_t>(sda >> 8);
    uint8_t sb[64];
    lhal::v2::data::MemorySink ss(sb, sizeof(sb));
    lhal::v2::bytecode::BytecodeEncoder enc{ss};
    (void)enc.busCreate(lhal::v2::types::bus_kind_t::I2C, static_cast<uint8_t>(bus_id), 0xFF, {pin, 4});
    (void)enc.end();
    auto r = host.session->request({sb, ss.written()});
    if (!r.has_value()) {
        ::printf("  request failed: %d\n", static_cast<int>(r.error()));
    } else {
        auto resp = host.session->lastResponse();
        lhal::v2::remote::ResponseDecoder runner;
        (void)runner.decode(resp);
        if (runner.statusReported() && runner.reportedStatus() == lhal::v2::error::error_t::OK) {
            ::printf("  OK\n");
        } else if (runner.statusReported()) {
            ::printf("  FAILED (status=%d)\n", static_cast<int>(runner.reportedStatus()));
        } else {
            ::printf("  FAILED (no status)\n");
        }
    }
    // Quick probe 0x34 on the newly created bus
    lhal::v2::data::MemorySink ps(sb, sizeof(sb));
    lhal::v2::bytecode::BytecodeEncoder pe{ps};
    auto pcfg    = lhal::v2::i2c::MasterAccessConfig{}.setAddress(0x34);
    auto encoded = pe.configure(static_cast<uint8_t>(bus_id), pcfg);

    lhal::v2::i2c::TransferDesc pdesc{};
    if (encoded.has_value()) encoded = pe.transfer(static_cast<uint8_t>(bus_id), pdesc, {}, 0);
    if (encoded.has_value()) encoded = pe.end();
    if (!encoded.has_value()) {
        ::printf("  probe bytecode encode failed: %d\n", static_cast<int>(encoded.error()));
        return;
    }
    auto pr = host.session->request({sb, ps.written()});
    if (!pr.has_value()) {
        ::printf("  probe 0x34: no response\n");
    } else {
        auto probe_resp = host.session->lastResponse();
        lhal::v2::remote::ResponseDecoder probe_runner;
        (void)probe_runner.decode(probe_resp);
        if (probe_runner.statusReported() && probe_runner.reportedStatus() == lhal::v2::error::error_t::OK) {
            ::printf("  probe 0x34: ACK\n");
        } else {
            ::printf("  probe 0x34: NACK\n");
        }
    }
}

// ---------------------------------------------------------------------------
// Helper: run a one-shot bus-create request and print OK/FAILED.
// ---------------------------------------------------------------------------
void runBusCreate(MuxHostEndpoint& host, lhal::v2::types::bus_kind_t kind, int bus_id, const uint8_t* pin, size_t pin_len)
{
    uint8_t sb[64];
    lhal::v2::data::MemorySink ss(sb, sizeof(sb));
    lhal::v2::bytecode::BytecodeEncoder enc{ss};
    (void)enc.busCreate(kind, static_cast<uint8_t>(bus_id), 0xFF, {pin, pin_len});
    (void)enc.end();
    auto r = host.session->request({sb, ss.written()});
    if (!r.has_value()) {
        ::printf("  request failed: %d\n", static_cast<int>(r.error()));
        return;
    }
    auto resp = host.session->lastResponse();
    lhal::v2::remote::ResponseDecoder runner;
    (void)runner.decode(resp);
    ::printf("  %s\n",
             (runner.statusReported() && runner.reportedStatus() == lhal::v2::error::error_t::OK) ? "OK" : "FAILED");
}

// ---------------------------------------------------------------------------
// Test: dynamic SPI bus create
// pin_config: [clk:i16LE][mosi:i16LE][miso:i16LE]
// ---------------------------------------------------------------------------
void testSpiCreate(MuxHostEndpoint& host, int clk, int mosi, int miso, int bus_id)
{
    ::printf("\n--- BusCreate SPI (clk=%d mosi=%d miso=%d bus_id=%d) ---\n", clk, mosi, miso, bus_id);
    uint8_t pin[6];
    pin[0] = static_cast<uint8_t>(clk);
    pin[1] = static_cast<uint8_t>(clk >> 8);
    pin[2] = static_cast<uint8_t>(mosi);
    pin[3] = static_cast<uint8_t>(mosi >> 8);
    pin[4] = static_cast<uint8_t>(miso);
    pin[5] = static_cast<uint8_t>(miso >> 8);
    runBusCreate(host, lhal::v2::types::bus_kind_t::SPI, bus_id, pin, sizeof(pin));
}

// ---------------------------------------------------------------------------
// Test: dynamic UART bus create
// pin_config: [tx:i16LE][rx:i16LE][port_num:u8][rx_buf_unit:u8][tx_buf_unit:u8]
// Buffer units are page counts (one page = 256 bytes on the device side).
// ---------------------------------------------------------------------------
void testUartCreate(MuxHostEndpoint& host, int tx, int rx, int bus_id, int rx_buf_pages, int tx_buf_pages)
{
    ::printf("\n--- BusCreate UART (tx=%d rx=%d bus_id=%d rx_pages=%d tx_pages=%d) ---\n", tx, rx, bus_id, rx_buf_pages,
             tx_buf_pages);
    uint8_t pin[7];
    pin[0] = static_cast<uint8_t>(tx);
    pin[1] = static_cast<uint8_t>(tx >> 8);
    pin[2] = static_cast<uint8_t>(rx);
    pin[3] = static_cast<uint8_t>(rx >> 8);
    pin[4] = 0;  // port_num
    pin[5] = static_cast<uint8_t>(rx_buf_pages);
    pin[6] = static_cast<uint8_t>(tx_buf_pages);
    runBusCreate(host, lhal::v2::types::bus_kind_t::UART, bus_id, pin, sizeof(pin));
}

// ---------------------------------------------------------------------------
// Test: dynamic I2S bus create
// pin_config: [bclk:i16LE][ws:i16LE][dout:i16LE][din:i16LE][role:u8][tx_buf_kB:u8][rx_buf_kB:u8]
// role: 0 = Master, 1 = Slave.
// ---------------------------------------------------------------------------
void testI2sCreate(MuxHostEndpoint& host, int bclk, int ws, int dout, int din, int bus_id, int role, int tx_kB,
                   int rx_kB)
{
    ::printf("\n--- BusCreate I2S (bclk=%d ws=%d dout=%d din=%d bus_id=%d role=%d tx=%dkB rx=%dkB) ---\n", bclk, ws,
             dout, din, bus_id, role, tx_kB, rx_kB);
    uint8_t pin[11];
    pin[0]  = static_cast<uint8_t>(bclk);
    pin[1]  = static_cast<uint8_t>(bclk >> 8);
    pin[2]  = static_cast<uint8_t>(ws);
    pin[3]  = static_cast<uint8_t>(ws >> 8);
    pin[4]  = static_cast<uint8_t>(dout);
    pin[5]  = static_cast<uint8_t>(dout >> 8);
    pin[6]  = static_cast<uint8_t>(din);
    pin[7]  = static_cast<uint8_t>(din >> 8);
    pin[8]  = static_cast<uint8_t>(role);
    pin[9]  = static_cast<uint8_t>(tx_kB);
    pin[10] = static_cast<uint8_t>(rx_kB);
    runBusCreate(host, lhal::v2::types::bus_kind_t::I2S, bus_id, pin, sizeof(pin));
}

// ---------------------------------------------------------------------------
// Test: UART transfer (write text, then read back rx_len bytes)
// ---------------------------------------------------------------------------
void testUartXfer(MuxHostEndpoint& host, int bus_id, const char* text, size_t rx_len)
{
    size_t tx_len = ::strlen(text);
    if (rx_len == 0) {
        rx_len = tx_len;
    }
    ::printf("\n--- UART Transfer (bus_id=%d tx=%zu rx=%zu) ---\n", bus_id, tx_len, rx_len);

    uint8_t script_buf[128];
    lhal::v2::data::MemorySink script_sink(script_buf, sizeof(script_buf));
    lhal::v2::bytecode::BytecodeEncoder enc{script_sink};
    auto cfg = lhal::v2::uart::AccessConfig{}
                   .setBaudRate(115200)
                   .setFirstByteTimeout(lhal::v2::bus::WaitFor::ms(500))
                   .setInterByteTimeout(lhal::v2::bus::WaitFor::ms(20))
                   .setWriteTimeout(lhal::v2::bus::WaitFor::ms(500));
    auto encoded = enc.configure(static_cast<uint8_t>(bus_id), cfg);

    if (encoded.has_value())
        encoded =
            enc.uartTransfer(static_cast<uint8_t>(bus_id), {reinterpret_cast<const uint8_t*>(text), tx_len}, rx_len, 0);
    if (encoded.has_value()) encoded = enc.end();
    if (!encoded.has_value()) {
        ::printf("  bytecode encode failed: %d\n", static_cast<int>(encoded.error()));
        return;
    }

    auto r = host.session->request({script_buf, script_sink.written()});
    if (!r.has_value()) {
        ::printf("  request failed: %d\n", static_cast<int>(r.error()));
        return;
    }
    auto resp = host.session->lastResponse();
    lhal::v2::remote::ResponseDecoder runner;
    auto run_r = runner.decode(resp);
    if (resp.size == 0 || !run_r.has_value() || !runner.statusReported()) {
        ::printf("  decode failed\n");
        return;
    }
    if (runner.reportedStatus() != lhal::v2::error::error_t::OK) {
        ::printf("  error: %d\n", static_cast<int>(runner.reportedStatus()));
        return;
    }
    auto stored = runner.storedData(0);
    ::printf("  rx [%zu byte(s)]:", stored.size);
    for (size_t i = 0; i < stored.size; ++i) {
        ::printf(" 0x%02X", stored.data[i]);
    }
    ::printf("\n");
}

// ---------------------------------------------------------------------------
// Test: SPI bytecode transfer (configure + small ramp transfer)
// ---------------------------------------------------------------------------
void testSpiBytecode(MuxHostEndpoint& host, int bus_id, int mode, int freq, int cs, size_t tx_len)
{
    ::printf("\n--- SPI Bytecode Transfer (bus_id=%d mode=%d freq=%d cs=%d tx=%zu) ---\n", bus_id, mode, freq, cs,
             tx_len);
    if (mode < 0 || mode > 3) {
        ::printf("  SPI mode must be between 0 and 3\n");
        return;
    }
    if (tx_len > 64) {
        tx_len = 64;  // keep within the script buffer
    }

    uint8_t script_buf[128];
    lhal::v2::data::MemorySink script_sink(script_buf, sizeof(script_buf));
    lhal::v2::bytecode::BytecodeEncoder enc{script_sink};
    auto cfg = lhal::v2::spi::MasterAccessConfig{}
                   .setPinCs(static_cast<lhal::v2::types::gpio_number_t>(cs))
                   .setFreq(static_cast<uint32_t>(freq))
                   .setSpiMode(static_cast<lhal::v2::spi::Mode>(mode));
    auto encoded = enc.configure(static_cast<uint8_t>(bus_id), cfg);

    uint8_t tx_data[64];
    for (size_t i = 0; i < tx_len; ++i) {
        tx_data[i] = static_cast<uint8_t>(i);
    }
    lhal::v2::spi::TransferDesc desc{};
    if (encoded.has_value()) encoded = enc.transfer(static_cast<uint8_t>(bus_id), desc, {tx_data, tx_len}, tx_len, 0);
    if (encoded.has_value()) encoded = enc.end();
    if (!encoded.has_value()) {
        ::printf("  bytecode encode failed: %d\n", static_cast<int>(encoded.error()));
        return;
    }

    auto r = host.session->request({script_buf, script_sink.written()});
    if (!r.has_value()) {
        ::printf("  request failed: %d\n", static_cast<int>(r.error()));
        return;
    }
    auto resp = host.session->lastResponse();
    lhal::v2::remote::ResponseDecoder runner;
    auto run_r = runner.decode(resp);
    if (resp.size == 0 || !run_r.has_value() || !runner.statusReported()) {
        ::printf("  decode failed\n");
        return;
    }
    if (runner.reportedStatus() != lhal::v2::error::error_t::OK) {
        ::printf("  error: %d\n", static_cast<int>(runner.reportedStatus()));
        return;
    }
    auto stored = runner.storedData(0);
    ::printf("  rx [%zu byte(s)]:", stored.size);
    for (size_t i = 0; i < stored.size; ++i) {
        ::printf(" 0x%02X", stored.data[i]);
    }
    ::printf("\n");
}

// ---------------------------------------------------------------------------
// Test: device reset (optionally wait for reconnect on serial transports)
// ---------------------------------------------------------------------------
bool testReset(MuxHostEndpoint& host, const char* port_buf, bool wait)
{
    ::printf("\n--- Sending Reset ---\n");
    auto r = host.session->reset();
    ::printf("  Reset %s\n", r.has_value() ? "sent" : "FAILED");
    if (!wait) {
        ::usleep(100 * 1000);
        return false;  // caller should exit
    }
    ::printf("  Waiting for reboot...\n");
    host.close();
    bool reconnected = false;
    for (int attempt = 0; attempt < 30; ++attempt) {
        ::usleep(500 * 1000);
        if (!host.is_tcp && ::access(port_buf, F_OK) != 0) {
            continue;
        }
        ::usleep(300 * 1000);
        if (!host.connect(port_buf)) {
            continue;
        }
        if (host.session->hello().has_value()) {
            reconnected = true;
            break;
        }
        host.close();
    }
    ::printf("  Reconnect Hello %s\n", reconnected ? "OK" : "FAILED");
    return reconnected;
}

// ---------------------------------------------------------------------------
// Test: ping N times, report success ratio
// ---------------------------------------------------------------------------
void testPing(MuxHostEndpoint& host, int count)
{
    if (count <= 0) {
        count = 10;
    }
    int ok  = 0;
    auto t0 = lhal::v2::runtime::millis();
    for (int i = 0; i < count; ++i) {
        if (host.session->ping().has_value()) {
            ++ok;
        }
    }
    auto elapsed = static_cast<uint32_t>(lhal::v2::runtime::millis()) - static_cast<uint32_t>(t0);
    double rtt   = count > 0 ? static_cast<double>(elapsed) / count : 0.0;
    ::printf("\n--- Ping ---\n");
    ::printf("  ping %d/%d  (avg RTT %.2f ms)\n", ok, count, rtt);
}

// ---------------------------------------------------------------------------
// SPI repeat test (64-byte rounds) — exercises the data channel.
// ---------------------------------------------------------------------------
void testSpiRepeat(MuxHostEndpoint& host, size_t xfer_size, size_t max_rounds)
{
    ::printf("\n--- SPI repeat test: %zu bytes x %zu rounds ---\n", xfer_size, max_rounds);
    static constexpr size_t kMaxXfer = sizeof(host.tx_scratch);
    if (xfer_size > kMaxXfer) {
        xfer_size = kMaxXfer;
    }
    static uint8_t tx_buf[kMaxXfer];
    static uint8_t rx_buf[kMaxXfer];
    for (size_t i = 0; i < xfer_size; ++i) {
        tx_buf[i] = static_cast<uint8_t>(i);
    }

    lhal::v2::spi::Bus_remote bus{*host.session, kSpiBusId};
    lhal::v2::spi::MasterAccessConfig cfg{};
    lhal::v2::spi::TransferDesc desc;
    lhal::v2::spi::MasterAccessor accessor{bus, cfg};

    size_t ok = 0;
    auto t0   = lhal::v2::runtime::millis();
    for (size_t round = 0; round < max_rounds; ++round) {
        lhal::v2::data::MemorySource src{tx_buf, xfer_size};
        lhal::v2::data::MemorySink dst{rx_buf, xfer_size};
        auto begun = accessor.beginAccess();
        if (!begun.has_value()) {
            continue;
        }
        auto r     = accessor.transfer(desc, &src, xfer_size, &dst, xfer_size);
        auto ended = accessor.endAccess();
        if (r.has_value() && ended.has_value()) {
            ++ok;
        }
    }
    auto elapsed = static_cast<uint32_t>(lhal::v2::runtime::millis()) - static_cast<uint32_t>(t0);
    ::printf("  %zu/%zu rounds OK (%u ms total)\n", ok, max_rounds, elapsed);
}

void printCaps(MuxHostEndpoint& host)
{
    ::printf("\n--- Capabilities ---\n");
    ::printf("  remote proto v%u\n", static_cast<unsigned>(host.proto_ver));
    ::printf("  flags: 0x%02X (%s%s%s%s%s)\n", static_cast<unsigned>(host.caps_flags),
             (host.caps_flags & 0x01) ? "has_gpio" : "", ((host.caps_flags & 0x03) == 0x03) ? " | " : "",
             (host.caps_flags & 0x02) ? "supports_bus_create" : "",
             (host.caps_flags & lhal::v2::remote::kHelloFlagBusCapabilities) ? " | " : "",
             (host.caps_flags & lhal::v2::remote::kHelloFlagBusCapabilities) ? "bus_capabilities" : "");
    ::printf("  bus_count: %u\n", static_cast<unsigned>(host.bus_count));
    for (size_t i = 0; i < host.capabilities.bus_count; ++i) {
        const auto& entry = host.capabilities.buses[i];
        const auto& caps  = entry.capabilities;
        ::printf("  bus[%zu]: kind=%u id=%u generation=%u tx=%s rx=%s hardware=%s", i,
                 static_cast<unsigned>(entry.kind), static_cast<unsigned>(entry.bus_id),
                 static_cast<unsigned>(caps.generation()),
                 caps.supports(lhal::v2::bus::BusFeature::Transmit) ? "yes" : "no",
                 caps.supports(lhal::v2::bus::BusFeature::Receive) ? "yes" : "no",
                 caps.supports(lhal::v2::bus::BusFeature::HardwareBackend) ? "yes" : "no");
        const auto frequency = caps.limit(lhal::v2::bus::BusLimit::MaxFrequencyHz);
        if (frequency.has_value()) {
            ::printf(" max_hz=%u", static_cast<unsigned>(frequency.value()));
        }
        ::printf("\n");
    }
}

void printUsage(const char* prog)
{
    ::printf("Usage: %s [options] [port] [baud] [command [args...]]\n", prog);
    ::printf("\n");
    ::printf("  port            Serial device path or tcp:<host>:<port> (default: auto-discover)\n");
    ::printf("  baud            Baud rate (default: 3000000)\n");
    ::printf("\nOptions:\n");
    ::printf("  --hello-deadline-ms <ms>    Retry the initial hello until this deadline\n");
    ::printf("                              (default: single attempt; for endpoints still booting)\n");
    ::printf("  --response-timeout-ms <ms>  Override the per-request response timeout\n");
    ::printf("\n");
    ::printf("With a command, runs that single command and exits. With no command,\n");
    ::printf("reads commands line-by-line from stdin (REPL mode) until EOF or quit.\n");
    ::printf("\nCommands:\n");
    ::printf("  caps                      Show device capabilities from the hello exchange\n");
    ::printf("  ping                      Ping the device 10 times, report success ratio\n");
    ::printf("  reset                     Send reset and exit\n");
    ::printf("  reset-wait                Send reset, wait for re-enumeration, reconnect\n");
    ::printf("  i2c-create <scl> <sda> [bus_id]  Create a dynamic I2C bus\n");
    ::printf("  i2c-scan [bus_id]         I2C bus scan (alias: scan)\n");
    ::printf("  reg <addr> <reg> <len> [bus_id]  Read `len` bytes from an I2C register\n");
    ::printf("  regw <addr> <reg> <val> [bus_id]  Write one byte to an I2C register\n");
    ::printf("  gpio-read <pin>           Read a single GPIO pin\n");
    ::printf("  gpio-write <pin> <0|1>    Set pin mode to output, write, then read back\n");
    ::printf("  gpio-scan                 Read all GPIO pins 0-39\n");
    ::printf("  port-read [slot] [port]   Read a 32-bit GPIO port (default: slot=0 port=0)\n");
    ::printf("  port-write <slot> <port> <set> <clear>  Write port with W1TS/W1TC masks\n");
    ::printf("  spi-create <clk> <mosi> <miso> [bus_id]  Create a dynamic SPI bus\n");
    ::printf("  uart-create <tx> <rx> [bus_id] [rx_pages] [tx_pages]  Create a dynamic UART bus\n");
    ::printf("  uart-xfer <bus_id> <text> [rx_len]  UART send/receive test\n");
    ::printf("  i2s-create <bclk> <ws> <dout> <din> [bus_id] [role] [tx_kB] [rx_kB]  Create a dynamic I2S bus\n");
    ::printf("  spi-bytecode <bus_id> [mode] [freq] [cs] [tx_len]  SPI bytecode transfer test\n");
    ::printf("  large [size]              Single full-duplex SPI transfer (default and max: %zu bytes)\n",
             kSpiTransferLimit);
    ::printf("  spi-repeat [bytes] [rounds]  SPI repeat test (default: 64 bytes x 200 rounds)\n");
    ::printf("  help                      Show this help\n");
    ::printf("  quit / exit               Leave REPL mode\n");
}

// Tokenize `line` (in place) into argv-style tokens split on whitespace.
// Returns the token count; tokens[] point into `line`.
size_t tokenize(char* line, char** tokens, size_t max_tokens)
{
    size_t n = 0;
    char* p  = line;
    while (*p != '\0' && n < max_tokens) {
        while (*p == ' ' || *p == '\t') {
            ++p;
        }
        if (*p == '\0') {
            break;
        }
        tokens[n++] = p;
        while (*p != '\0' && *p != ' ' && *p != '\t') {
            ++p;
        }
        if (*p != '\0') {
            *p++ = '\0';
        }
    }
    return n;
}

// Dispatch a single command line. Returns false to request quit, true to
// continue. `port_buf` is needed for reset-wait reconnect; `prog` for help.
bool dispatchCommand(MuxHostEndpoint& host, const char* prog, const char* port_buf, const char* line)
{
    char buf[1024];
    ::snprintf(buf, sizeof(buf), "%s", line);
    char* tok[16];
    size_t ntok = tokenize(buf, tok, sizeof(tok) / sizeof(tok[0]));
    if (ntok == 0) {
        return true;
    }
    const char* cmd = tok[0];

    auto argInt = [&](size_t idx, int def) -> int {
        return idx < ntok ? static_cast<int>(::strtol(tok[idx], nullptr, 0)) : def;
    };
    auto argSize = [&](size_t idx, size_t def) -> size_t {
        return idx < ntok ? static_cast<size_t>(::strtoul(tok[idx], nullptr, 0)) : def;
    };

    if (::strcmp(cmd, "quit") == 0 || ::strcmp(cmd, "exit") == 0) {
        return false;
    }
    if (::strcmp(cmd, "help") == 0) {
        printUsage(prog);
    } else if (::strcmp(cmd, "caps") == 0) {
        printCaps(host);
    } else if (::strcmp(cmd, "ping") == 0) {
        testPing(host, argInt(1, 10));
    } else if (::strcmp(cmd, "reset") == 0) {
        return testReset(host, port_buf, false);
    } else if (::strcmp(cmd, "reset-wait") == 0) {
        return testReset(host, port_buf, true);
    } else if (::strcmp(cmd, "i2c-create") == 0) {
        testI2cCreate(host, argInt(1, 0), argInt(2, 0), argInt(3, 0));
    } else if (::strcmp(cmd, "i2c-scan") == 0 || ::strcmp(cmd, "scan") == 0) {
        testI2cScan(host, argInt(1, 0));
    } else if (::strcmp(cmd, "regw") == 0) {
        testRegWrite(host, argInt(1, 0), argInt(2, 0), argInt(3, 0), argInt(4, 0));
    } else if (::strcmp(cmd, "reg") == 0) {
        testRegRead(host, argInt(1, 0), argInt(2, 0), argInt(3, 1), argInt(4, 0));
    } else if (::strcmp(cmd, "gpio-read") == 0) {
        testGpioRead(host, argInt(1, 0));
    } else if (::strcmp(cmd, "gpio-write") == 0) {
        int pin  = argInt(1, 0);
        bool val = argInt(2, 0) != 0;
        ::printf("\n--- GPIO Write ---\n");
        testGpioSetMode(host, pin, lhal::v2::types::gpio_mode_t::Output);
        int werr = testGpioWrite(host, pin, val);
        if (werr != 0) {
            // A denied pin (outside the device allowlist) surfaces here.
            ::printf("  gpio-write pin %d = %d error %d (denied?)\n", pin, val ? 1 : 0, werr);
        } else {
            testGpioRead(host, pin);
        }
    } else if (::strcmp(cmd, "gpio-scan") == 0) {
        ::printf("\n--- GPIO Scan (read all non-denied pins) ---\n");
        for (int p = 0; p < 40; ++p) {
            testGpioRead(host, p);
        }
    } else if (::strcmp(cmd, "port-read") == 0) {
        testPortRead(host, argInt(1, 0), argInt(2, 0));
    } else if (::strcmp(cmd, "port-write") == 0) {
        testPortWrite(host, argInt(1, 0), argInt(2, 0), static_cast<uint32_t>(argSize(3, 0)),
                      static_cast<uint32_t>(argSize(4, 0)));
        testPortRead(host, argInt(1, 0), argInt(2, 0));
    } else if (::strcmp(cmd, "spi-create") == 0) {
        testSpiCreate(host, argInt(1, 0), argInt(2, 0), argInt(3, 0), argInt(4, 3));
    } else if (::strcmp(cmd, "uart-create") == 0) {
        testUartCreate(host, argInt(1, 0), argInt(2, 0), argInt(3, 0), argInt(4, 8), argInt(5, 2));
    } else if (::strcmp(cmd, "uart-xfer") == 0) {
        testUartXfer(host, argInt(1, 0), ntok > 2 ? tok[2] : "HELLO", argSize(3, 0));
    } else if (::strcmp(cmd, "i2s-create") == 0) {
        testI2sCreate(host, argInt(1, -1), argInt(2, -1), argInt(3, -1), argInt(4, -1), argInt(5, 0), argInt(6, 0),
                      argInt(7, 8), argInt(8, 8));
    } else if (::strcmp(cmd, "spi-bytecode") == 0) {
        testSpiBytecode(host, argInt(1, 0), argInt(2, 0), argInt(3, 1000000), argInt(4, -1), argSize(5, 8));
    } else if (::strcmp(cmd, "large") == 0) {
        testSpiTransfer(host, argSize(1, kSpiTransferLimit));
    } else if (::strcmp(cmd, "spi-repeat") == 0) {
        testSpiRepeat(host, argSize(1, 64), argSize(2, 200));
    } else {
        ::printf("unknown command: %s (try 'help')\n", cmd);
    }
    return true;
}

}  // namespace

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------
int main(int argc, char** argv)
{
    ::setvbuf(stdout, nullptr, _IOLBF, 0);

    // Leading options (before the positional port/baud/command arguments).
    uint32_t hello_deadline_ms   = 0;
    uint32_t response_timeout_ms = 0;
    int argi                     = 1;
    while (argi < argc && ::strncmp(argv[argi], "--", 2) == 0 && ::strcmp(argv[argi], "--help") != 0) {
        if (::strcmp(argv[argi], "--hello-deadline-ms") == 0 && argi + 1 < argc) {
            hello_deadline_ms = static_cast<uint32_t>(::strtoul(argv[++argi], nullptr, 10));
        } else if (::strcmp(argv[argi], "--response-timeout-ms") == 0 && argi + 1 < argc) {
            response_timeout_ms = static_cast<uint32_t>(::strtoul(argv[++argi], nullptr, 10));
        } else {
            ::fprintf(stderr, "unknown option: %s (try '%s --help')\n", argv[argi], argv[0]);
            return 2;
        }
        ++argi;
    }

    if (argi < argc &&
        (::strcmp(argv[argi], "help") == 0 || ::strcmp(argv[argi], "--help") == 0 || ::strcmp(argv[argi], "-h") == 0)) {
        printUsage(argv[0]);
        return 0;
    }

    const char* port    = argi < argc ? argv[argi] : nullptr;
    const uint32_t baud = argi + 1 < argc ? static_cast<uint32_t>(::strtoul(argv[argi + 1], nullptr, 10)) : 3000000;
    char port_buf[128]  = {};

    MuxHostEndpoint host{baud};
    host.response_timeout_ms = response_timeout_ms;
    bool hello_done          = false;

    if (port != nullptr) {
        ::snprintf(port_buf, sizeof(port_buf), "%s", port);
        if (!host.connect(port_buf)) {
            return 1;
        }
        ::printf("using %s @ %u baud\n", port_buf, static_cast<unsigned>(baud));
    } else {
        if (!autoDiscover(host, port_buf, sizeof(port_buf))) {
            ::fprintf(stderr, "no mux device found\n");
            return 1;
        }
        hello_done = true;  // autoDiscover already completed a hello exchange
        ::printf("using %s @ %u baud\n", port_buf, static_cast<unsigned>(baud));
    }

    // Hello (capture caps for the `caps` command and the proto banner).
    if (!hello_done) {
        auto hello_r = host.session->hello();
        // A device that is still booting (slow hardware or emulation) can
        // lose HelloReq bytes that arrive before its serve loop is up. With
        // --hello-deadline-ms, keep re-sending hello until the deadline
        // instead of failing on the first silent attempt.
        if (!hello_r.has_value() && hello_deadline_ms != 0) {
            const uint64_t t0 = monotonicMs();
            while (!hello_r.has_value() && monotonicMs() - t0 < hello_deadline_ms) {
                ::usleep(200 * 1000);
                hello_r = host.session->hello();
            }
        }
        if (!hello_r.has_value()) {
            ::fprintf(stderr, "hello failed: %d\n", static_cast<int>(hello_r.error()));
            return 1;
        }
    }
    {
        auto decoded = lhal::v2::remote::detail::decodeHelloCaps(host.session->lastResponse());
        if (!decoded.has_value()) {
            ::fprintf(stderr, "invalid hello capabilities: %d\n", static_cast<int>(decoded.error()));
            return 1;
        }
        host.capabilities = decoded.value();
        host.proto_ver    = host.capabilities.proto_ver;
        host.caps_flags   = host.session->lastResponse().size >= 2 ? host.session->lastResponse().data[1] : 0;
        host.bus_count    = static_cast<uint8_t>(host.capabilities.bus_count);
    }
    ::printf("remote proto v%u, flags 0x%02X, %u bus(es)\n", static_cast<unsigned>(host.proto_ver),
             static_cast<unsigned>(host.caps_flags), static_cast<unsigned>(host.bus_count));

    // argv mode: remaining arguments joined into a single command line, run once.
    if (argc > argi + 2) {
        char cmdline[1024] = {};
        size_t off         = 0;
        for (int i = argi + 2; i < argc; ++i) {
            int w = ::snprintf(cmdline + off, sizeof(cmdline) - off, (i == argi + 2) ? "%s" : " %s", argv[i]);
            if (w < 0 || static_cast<size_t>(w) >= sizeof(cmdline) - off) {
                break;
            }
            off += static_cast<size_t>(w);
        }
        if (!dispatchCommand(host, argv[0], port_buf, cmdline)) {
            return 1;
        }
        return 0;
    }

    // REPL mode: read commands line-by-line from stdin.
    char line[1024];
    while (::fgets(line, sizeof(line), stdin) != nullptr) {
        size_t len = ::strlen(line);
        if (len > 0 && line[len - 1] == '\n') {
            line[len - 1] = '\0';
        }
        if (line[0] == '\0') {
            continue;
        }
        if (!dispatchCommand(host, argv[0], port_buf, line)) {
            break;
        }
    }
    return 0;
}

#endif  // !ARDUINO
