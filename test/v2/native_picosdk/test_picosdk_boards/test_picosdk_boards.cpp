// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <LovyanHAL_v2.hpp>
#include <lhal/v2/boards/pimoroni/picosystem.hpp>
#include <lhal/v2/boards/waveshare/rp2350_touch_lcd_2.hpp>
#include <lhal/v2/hal/display/strip_session.hpp>

#include <cstdint>
#include <vector>

namespace {

using lhal_fake_pico::claimedDmaChannelCount;
using lhal_fake_pico::clockHz;
using lhal_fake_pico::fakeDma;
using lhal_fake_pico::fakeGpioPins;
using lhal_fake_pico::fakePwmSlices;
using lhal_fake_pico::fakeSpiStates;
using lhal_fake_pico::gpioEventHook;
using lhal_fake_pico::gpioFuncHook;
using lhal_fake_pico::pwmLevelHook;
using lhal_fake_pico::resetDma;
using lhal_fake_pico::resetGpio;
using lhal_fake_pico::resetPwm;
using lhal_fake_pico::resetSpi;
using lhal_fake_pico::resetTime;

struct SpiCmdRecord {
    uint8_t cmd = 0u;
    std::vector<uint8_t> data;
};

// Parse D/C-tagged SPI stream into command + data sequences.
std::vector<SpiCmdRecord> parseSpiCommands(const std::vector<lhal_fake_pico::FakeSpiState::SpiByte>& log)
{
    std::vector<SpiCmdRecord> out;
    for (const auto& b : log) {
        if (!b.dc) {
            out.push_back(SpiCmdRecord{b.value, {}});
        } else if (!out.empty()) {
            out.back().data.push_back(b.value);
        }
    }
    return out;
}

// Verify a [len|0x80, cmd, params..., 0xFF] table appears contiguously starting at `start_idx`.
size_t expectCmdTable(const std::vector<SpiCmdRecord>& cmds, size_t start_idx, const uint8_t* table)
{
    size_t idx       = start_idx;
    const uint8_t* p = table;
    while (*p != 0xFFu) {
        const uint8_t plen = static_cast<uint8_t>(*p & 0x7Fu);
        const uint8_t cmd  = p[1];
        EXPECT_LT(idx, cmds.size());
        if (idx >= cmds.size()) {
            return idx;
        }
        EXPECT_EQ(cmds[idx].cmd, cmd);
        EXPECT_EQ(cmds[idx].data.size(), plen);
        for (uint8_t i = 0u; i < plen && i < cmds[idx].data.size(); ++i) {
            EXPECT_EQ(cmds[idx].data[i], p[2 + i]);
        }
        ++idx;
        p += static_cast<size_t>(2u + plen);
    }
    return idx;
}

// Minimal bit-banged I2C slave simulator for CST816D (addr 0x15) on GPIO 12/13.
struct FakeCst816dSlave {
    unsigned int sda_pin = 12u;
    unsigned int scl_pin = 13u;
    uint8_t addr         = 0x15u;
    bool respond         = false;
    bool prev_sda        = true;
    bool prev_scl        = true;
    bool slave_sda_low   = false;

    enum class Phase : uint8_t {
        Idle,
        Addr,
        AckAddr,
        AckReadHold,
        AckWriteHold,
        RxData,
        AckRx,
        AckRxHold,
        TxData,
        AckTx
    };
    Phase phase            = Phase::Idle;
    uint8_t bit_idx        = 0u;
    uint8_t cur            = 0u;
    bool is_read           = false;
    uint8_t reg_ptr        = 0u;
    uint8_t auto_sleep_off = 0u;  // register 0xFE
    bool reg_set           = false;

    bool touch_down = false;
    uint16_t tx     = 0u;
    uint16_t ty     = 0u;

    void reset(bool enable_respond)
    {
        respond        = enable_respond;
        prev_sda       = true;
        prev_scl       = true;
        slave_sda_low  = false;
        phase          = Phase::Idle;
        bit_idx        = 0u;
        cur            = 0u;
        is_read        = false;
        reg_ptr        = 0u;
        auto_sleep_off = 0u;
        reg_set        = false;
        touch_down     = false;
        tx             = 0u;
        ty             = 0u;
        updatePads();
    }

    bool masterDrivesLow(unsigned int pin) const
    {
        const auto& p = fakeGpioPins()[pin];
        return p.dir_out && !p.out_level;
    }

    void updatePads()
    {
        auto* pins             = fakeGpioPins();
        const bool sda_low     = masterDrivesLow(sda_pin) || slave_sda_low;
        const bool scl_low     = masterDrivesLow(scl_pin);
        pins[sda_pin].in_level = !sda_low;
        pins[scl_pin].in_level = !scl_low;
    }

    uint8_t readRegByte(uint8_t reg) const
    {
        switch (reg) {
            case 0xA7u:
                return 0xB6u;  // CST816D chip ID
            case 0x02u:
                return touch_down ? 1u : 0u;
            case 0x03u:
                return static_cast<uint8_t>((tx >> 8) & 0x0Fu);
            case 0x04u:
                return static_cast<uint8_t>(tx & 0xFFu);
            case 0x05u:
                return static_cast<uint8_t>((ty >> 8) & 0x0Fu);
            case 0x06u:
                return static_cast<uint8_t>(ty & 0xFFu);
            default:
                return 0u;
        }
    }

    void onPinChange(unsigned int gpio)
    {
        if (gpio != sda_pin && gpio != scl_pin) {
            return;
        }
        const bool sda_m = !masterDrivesLow(sda_pin);
        const bool scl   = !masterDrivesLow(scl_pin);

        // START: SDA falls while SCL is high.
        if (prev_scl && scl && prev_sda && !sda_m) {
            phase         = Phase::Addr;
            bit_idx       = 0u;
            cur           = 0u;
            slave_sda_low = false;
            prev_sda      = sda_m;
            prev_scl      = scl;
            updatePads();
            return;
        }
        // STOP: SDA rises while SCL is high.
        if (prev_scl && scl && !prev_sda && sda_m) {
            phase         = Phase::Idle;
            slave_sda_low = false;
            prev_sda      = sda_m;
            prev_scl      = scl;
            updatePads();
            return;
        }

        // Rising edge of SCL: sample master bit.
        if (!prev_scl && scl) {
            switch (phase) {
                case Phase::Addr:
                    cur = static_cast<uint8_t>((static_cast<unsigned int>(cur) << 1u) | (sda_m ? 1u : 0u));
                    if (++bit_idx == 8u) {
                        is_read = (cur & 1u) != 0u;
                        phase   = Phase::AckAddr;
                    }
                    break;
                case Phase::RxData:
                    cur = static_cast<uint8_t>((static_cast<unsigned int>(cur) << 1u) | (sda_m ? 1u : 0u));
                    if (++bit_idx == 8u) {
                        if (!reg_set) {
                            reg_ptr = cur;
                            reg_set = true;
                        } else {
                            if (reg_ptr == 0xFEu) auto_sleep_off = cur;
                            ++reg_ptr;
                        }
                        phase = Phase::AckRx;
                    }
                    break;
                case Phase::AckTx:
                    // Master NACK ends read; ACK continues to next byte.
                    if (sda_m) {
                        phase = Phase::Idle;
                    } else {
                        ++reg_ptr;
                        cur     = readRegByte(reg_ptr);
                        bit_idx = 0u;
                        phase   = Phase::TxData;
                    }
                    break;
                default:
                    break;
            }
        }

        // Falling edge of SCL: drive slave ACK / TX bit.
        if (prev_scl && !scl) {
            switch (phase) {
                case Phase::AckAddr:
                    if (respond && ((cur >> 1) == addr)) {
                        slave_sda_low = true;
                        phase         = is_read ? Phase::AckReadHold : Phase::AckWriteHold;
                    } else {
                        slave_sda_low = false;
                        phase         = Phase::Idle;
                    }
                    break;
                case Phase::AckReadHold:
                    cur           = readRegByte(reg_ptr);
                    slave_sda_low = ((cur & 0x80u) == 0u);
                    bit_idx       = 1u;
                    phase         = Phase::TxData;
                    break;
                case Phase::AckWriteHold:
                    slave_sda_low = false;
                    reg_set       = false;
                    bit_idx       = 0u;
                    cur           = 0u;
                    phase         = Phase::RxData;
                    break;
                case Phase::AckRx:
                    slave_sda_low = true;
                    phase         = Phase::AckRxHold;
                    break;
                case Phase::AckRxHold:
                    slave_sda_low = false;
                    bit_idx       = 0u;
                    cur           = 0u;
                    phase         = Phase::RxData;
                    break;
                case Phase::RxData:
                    slave_sda_low = false;
                    break;
                case Phase::TxData:
                    if (bit_idx < 8u) {
                        slave_sda_low = ((cur & (0x80u >> bit_idx)) == 0u);
                        ++bit_idx;
                    } else {
                        slave_sda_low = false;
                        phase         = Phase::AckTx;
                    }
                    break;
                case Phase::AckTx:
                    slave_sda_low = false;
                    break;
                default:
                    slave_sda_low = false;
                    break;
            }
        }

        prev_sda = sda_m;
        prev_scl = scl;
        updatePads();
    }
};

struct Timeline {
    unsigned int rst_pin    = 0u;
    unsigned int bl_pin     = 0u;
    uint32_t seq            = 0u;
    uint32_t rst_low_seq    = 0u;
    uint32_t rst_high_seq   = 0u;
    uint32_t rst_low_count  = 0u;
    uint32_t first_cmd_seq  = 0u;
    uint32_t ramwr_seq      = 0u;
    uint32_t last_clear_seq = 0u;
    uint32_t clear_bytes    = 0u;
    uint32_t bl_on_seq      = 0u;
    bool in_ramwr           = false;
    FakeCst816dSlave i2c_slave{};

    void reset(unsigned int rst, unsigned int bl, bool enable_i2c_slave)
    {
        rst_pin        = rst;
        bl_pin         = bl;
        seq            = 0u;
        rst_low_seq    = 0u;
        rst_high_seq   = 0u;
        rst_low_count  = 0u;
        first_cmd_seq  = 0u;
        ramwr_seq      = 0u;
        last_clear_seq = 0u;
        clear_bytes    = 0u;
        bl_on_seq      = 0u;
        in_ramwr       = false;
        i2c_slave.reset(enable_i2c_slave);
    }
};

Timeline g_tl{};

void onGpioEvent(unsigned int gpio, bool is_put, bool value, bool dir_out)
{
    g_tl.i2c_slave.onPinChange(gpio);
    if (gpio == g_tl.rst_pin && is_put && dir_out) {
        if (!value) {
            ++g_tl.rst_low_count;
            if (g_tl.rst_low_seq == 0u) g_tl.rst_low_seq = ++g_tl.seq;
        } else if (g_tl.rst_low_seq != 0u && g_tl.rst_high_seq == 0u) {
            g_tl.rst_high_seq = ++g_tl.seq;
        }
    }
    if (gpio == g_tl.bl_pin && is_put && dir_out && value && g_tl.bl_on_seq == 0u) {
        g_tl.bl_on_seq = ++g_tl.seq;
    }
}

void onPwmLevel(unsigned int slice, unsigned int chan, uint16_t level)
{
    if (slice == pwm_gpio_to_slice_num(g_tl.bl_pin) && chan == pwm_gpio_to_channel(g_tl.bl_pin) && level > 0u &&
        g_tl.bl_on_seq == 0u) {
        g_tl.bl_on_seq = ++g_tl.seq;
    }
}

void onSpiTx(uint8_t value, bool dc)
{
    if (!dc) {
        if (g_tl.first_cmd_seq == 0u) g_tl.first_cmd_seq = ++g_tl.seq;
        if (value == 0x2Cu) {
            if (g_tl.ramwr_seq == 0u) g_tl.ramwr_seq = ++g_tl.seq;
            g_tl.in_ramwr = true;
        } else {
            g_tl.in_ramwr = false;
        }
    } else if (g_tl.in_ramwr) {
        ++g_tl.clear_bytes;
        g_tl.last_clear_seq = ++g_tl.seq;
    }
}

void resetAll(unsigned int dc_pin, unsigned int rst_pin, unsigned int bl_pin, bool enable_i2c_slave)
{
    clockHz() = 125000000u;
    resetTime();
    resetGpio();
    resetPwm();
    resetSpi();
    resetDma();
    g_tl.reset(rst_pin, bl_pin, enable_i2c_slave);
    gpioEventHook()            = &onGpioEvent;
    pwmLevelHook()             = &onPwmLevel;
    fakeSpiStates()[0].dc_pin  = static_cast<int>(dc_pin);
    fakeSpiStates()[0].tx_hook = &onSpiTx;
}

TEST(PicoSdkBoards, Rp2350TouchLcd2InitOrderPinsTouchAndEnd)
{
    using Board = lhal::v2::boards::waveshare::Rp2350TouchLcd2;
    // Literal hardware pin numbers from board schematic (independent of Board::kPin*).
    constexpr unsigned int kSclk = 18u, kMosi = 19u, kCs = 17u, kDc = 16u, kRst = 20u, kBl = 15u, kTpInt = 29u;
    resetAll(kDc, kRst, kBl, /*enable_i2c_slave=*/true);

    lhal::v2::Hal hal{};
    ASSERT_TRUE(hal.begin().has_value());
    Board board{};
    ASSERT_TRUE(board.begin(hal).has_value());
    EXPECT_STREQ(board.name(), "Waveshare RP2350-Touch-LCD-2");
    EXPECT_EQ(board.boardId(), lhal::v2::boards::kBoardIdUnknown);
    EXPECT_EQ(board.panelState(), lhal::v2::boards::SlotState::Ready);
    EXPECT_EQ(board.touchPanelState(), lhal::v2::boards::SlotState::Ready);
    EXPECT_EQ(board.displayCount(), 1u);
    EXPECT_EQ(board.brightnessCount(), 1u);
    EXPECT_EQ(board.touchPanelCount(), 1u);
    EXPECT_EQ(claimedDmaChannelCount(), 1u);

    // Pin assignments verified on fake GPIO against schematic literals.
    const auto* pins = fakeGpioPins();
    EXPECT_EQ(pins[kSclk].func, GPIO_FUNC_SPI);
    EXPECT_EQ(pins[kMosi].func, GPIO_FUNC_SPI);
    EXPECT_EQ(pins[kCs].func, GPIO_FUNC_SIO);
    EXPECT_TRUE(pins[kCs].dir_out);
    EXPECT_EQ(pins[kDc].func, GPIO_FUNC_SIO);
    EXPECT_TRUE(pins[kDc].dir_out);
    EXPECT_EQ(pins[kRst].func, GPIO_FUNC_SIO);
    EXPECT_TRUE(pins[kRst].dir_out);
    EXPECT_TRUE(pins[kRst].out_level);
    EXPECT_EQ(pins[kBl].func, GPIO_FUNC_PWM);
    const unsigned int bl_slice = pwm_gpio_to_slice_num(kBl);
    const unsigned int bl_chan  = pwm_gpio_to_channel(kBl);
    EXPECT_TRUE(fakePwmSlices()[bl_slice].enabled);
    EXPECT_EQ(fakePwmSlices()[bl_slice].cc[bl_chan], static_cast<uint16_t>(fakePwmSlices()[bl_slice].top + 1u));
    EXPECT_EQ(pins[kTpInt].func, GPIO_FUNC_SIO);
    EXPECT_FALSE(pins[kTpInt].dir_out);
    EXPECT_TRUE(pins[18].fast_slew);
    EXPECT_TRUE(pins[19].fast_slew);
    EXPECT_TRUE(pins[16].fast_slew);

    EXPECT_EQ(g_tl.i2c_slave.auto_sleep_off, 1u);
    // Shared RST must be pulsed only once (by display init, never again by touch).
    EXPECT_EQ(g_tl.rst_low_count, 1u);

    // Strict lifecycle order: RST -> init commands -> black clear -> backlight on.
    EXPECT_GT(g_tl.rst_low_seq, 0u);
    EXPECT_LT(g_tl.rst_low_seq, g_tl.rst_high_seq);
    EXPECT_LT(g_tl.rst_high_seq, g_tl.first_cmd_seq);
    EXPECT_LT(g_tl.first_cmd_seq, g_tl.ramwr_seq);
    EXPECT_LT(g_tl.ramwr_seq, g_tl.last_clear_seq);
    EXPECT_LT(g_tl.last_clear_seq, g_tl.bl_on_seq);
    EXPECT_EQ(g_tl.clear_bytes, static_cast<uint32_t>(Board::kScreenW) * Board::kScreenH * 2u);

    // Verify exact SPI command sequence (D/C-tagged).
    const auto cmds = parseSpiCommands(fakeSpiStates()[0].tx_dc_log);
    ASSERT_GE(cmds.size(), 20u);
    EXPECT_EQ(cmds[0].cmd, 0x11u);  // SLPOUT
    EXPECT_TRUE(cmds[0].data.empty());
    EXPECT_EQ(cmds[1].cmd, 0x36u);  // MADCTL: MX | BGR = 0x48
    ASSERT_EQ(cmds[1].data.size(), 1u);
    EXPECT_EQ(cmds[1].data[0], 0x48u);
    const size_t after_table = expectCmdTable(cmds, 2u, lhal::v2::boards::waveshare::kRp2350TouchLcd2SetupCmds);
    ASSERT_GE(cmds.size(), after_table + 7u);
    EXPECT_EQ(cmds[after_table + 0u].cmd, 0x3Au);  // COLMOD 0x55
    EXPECT_EQ(cmds[after_table + 1u].cmd, 0x36u);  // MADCTL 0x48
    ASSERT_EQ(cmds[after_table + 1u].data.size(), 1u);
    EXPECT_EQ(cmds[after_table + 1u].data[0], 0x48u);
    EXPECT_EQ(cmds[after_table + 2u].cmd, 0x21u);  // INVON
    EXPECT_EQ(cmds[after_table + 3u].cmd, 0x2Au);  // CASET
    EXPECT_EQ(cmds[after_table + 4u].cmd, 0x2Bu);  // RASET
    EXPECT_EQ(cmds[after_table + 5u].cmd, 0x2Cu);  // RAMWR (black clear)
    EXPECT_EQ(cmds[after_table + 5u].data.size(), static_cast<size_t>(Board::kScreenW) * Board::kScreenH * 2u);
    EXPECT_EQ(cmds[after_table + 5u].data.front(), 0x00u);
    EXPECT_EQ(cmds[after_table + 5u].data.back(), 0x00u);
    EXPECT_EQ(cmds[after_table + 6u].cmd, 0x29u);  // DISPON

    // Touch coordinates match upright portrait space.
    g_tl.i2c_slave.touch_down = true;
    g_tl.i2c_slave.tx         = 120u;
    g_tl.i2c_slave.ty         = 200u;
    lhal_if_v2_touch_point_t pt{};
    lhal_if_v2_touch_frame_t frame{};
    ASSERT_EQ(board.touchPanel(0u).read(&pt, 1u, frame), LHAL_IF_V2_OK);
    ASSERT_EQ(frame.count, 1u);
    EXPECT_EQ(pt.x, 120);
    EXPECT_EQ(pt.y, 200);

    // end() turns backlight off and releases pins + DMA.
    board.end();
    EXPECT_EQ(board.displayCount(), 0u);
    EXPECT_EQ(board.touchPanelCount(), 0u);
    EXPECT_EQ(board.panelState(), lhal::v2::boards::SlotState::NotStarted);
    EXPECT_EQ(board.touchPanelState(), lhal::v2::boards::SlotState::NotStarted);
    EXPECT_EQ(claimedDmaChannelCount(), 0u);
    EXPECT_FALSE(pins[Board::kPinBl].out_level);
    EXPECT_TRUE(pins[Board::kPinBl].dir_out);  // driven off, not floating
    EXPECT_FALSE(pins[Board::kPinRst].dir_out);
    EXPECT_FALSE(pins[Board::kPinCs].dir_out);
    EXPECT_FALSE(pins[Board::kPinDc].dir_out);
    EXPECT_EQ(pins[Board::kPinSclk].func, GPIO_FUNC_NULL);
    EXPECT_EQ(pins[Board::kPinMosi].func, GPIO_FUNC_NULL);
}

TEST(PicoSdkBoards, Rp2350TouchLcd2FailureHandling)
{
    using Board = lhal::v2::boards::waveshare::Rp2350TouchLcd2;

    // 1) Touch NACK: display stays Ready and usable, touchPanelState is Failed.
    resetAll(Board::kPinDc, Board::kPinRst, Board::kPinBl, /*enable_i2c_slave=*/false);
    {
        lhal::v2::Hal hal{};
        ASSERT_TRUE(hal.begin().has_value());
        Board board{};
        ASSERT_TRUE(board.begin(hal).has_value());
        EXPECT_EQ(board.panelState(), lhal::v2::boards::SlotState::Ready);
        EXPECT_EQ(board.displayCount(), 1u);
        EXPECT_EQ(board.touchPanelState(), lhal::v2::boards::SlotState::Failed);
        EXPECT_EQ(board.touchPanelCount(), 0u);
        const lhal_if_v2_image_rect_t r{0, 0, 8, 8};
        EXPECT_EQ(board.display(0u).fillRect(r, 0x00F8u), LHAL_IF_V2_OK);
        board.end();
    }

    // 2) Display init failure (DMA exhausted): panelState is Failed, backlight stays off.
    resetAll(Board::kPinDc, Board::kPinRst, Board::kPinBl, /*enable_i2c_slave=*/false);
    fakeDma().fail_claim = true;
    {
        lhal::v2::Hal hal{};
        ASSERT_TRUE(hal.begin().has_value());
        Board board{};
        ASSERT_TRUE(board.begin(hal).has_value());
        EXPECT_EQ(board.panelState(), lhal::v2::boards::SlotState::Failed);
        EXPECT_EQ(board.displayCount(), 0u);
        EXPECT_FALSE(fakeGpioPins()[Board::kPinBl].out_level);
        EXPECT_EQ(g_tl.bl_on_seq, 0u);
        board.end();
    }
}

TEST(PicoSdkBoards, OtherUserOfTheControllerKeepsItsPins)
{
    // The usual SPI wiring of pico2 has MISO on GPIO16, this board's D/C.
    using Board = lhal::v2::boards::waveshare::Rp2350TouchLcd2;
    resetAll(Board::kPinDc, Board::kPinRst, Board::kPinBl, /*enable_i2c_slave=*/false);
    lhal::v2::Hal hal{};
    ASSERT_TRUE(hal.begin().has_value());
    auto other = hal.SPI.acquire(lhal::v2::spi::BusConfig{}.setPinClk(18).setPinMosi(19).setPinMiso(16));
    ASSERT_TRUE(other.has_value());
    Board board{};
    ASSERT_TRUE(board.begin(hal).has_value());
    EXPECT_EQ(board.panelState(), lhal::v2::boards::SlotState::Failed);
    EXPECT_EQ(fakeGpioPins()[16].func, GPIO_FUNC_SPI);
    board.end();
    EXPECT_EQ(fakeGpioPins()[16].func, GPIO_FUNC_SPI);
    EXPECT_TRUE(hal.SPI.close(*other).has_value());
}

TEST(PicoSdkBoards, PicoSystemInitOrderPinsButtonsAndEnd)
{
    using Board = lhal::v2::boards::pimoroni::PicoSystem;
    // Literal hardware pin numbers from pimoroni_picosystem.h (independent of Board::kPin*).
    constexpr unsigned int kSclk = 6u, kMosi = 7u, kCs = 5u, kDc = 9u, kRst = 4u, kBl = 12u;
    resetAll(kDc, kRst, kBl, /*enable_i2c_slave=*/false);

    // Pull-up buttons idle High (UP=23, DOWN=20, LEFT=22, RIGHT=21, A=18, B=19, X=17, Y=16).
    const unsigned int btn_pins[8] = {23u, 20u, 22u, 21u, 18u, 19u, 17u, 16u};
    for (unsigned int p : btn_pins) {
        fakeGpioPins()[p].in_level = true;
    }

    lhal::v2::Hal hal{};
    ASSERT_TRUE(hal.begin().has_value());
    Board board{};
    ASSERT_TRUE(board.begin(hal).has_value());
    EXPECT_STREQ(board.name(), "Pimoroni PicoSystem");
    EXPECT_EQ(board.boardId(), lhal::v2::boards::kBoardIdUnknown);
    EXPECT_EQ(board.panelState(), lhal::v2::boards::SlotState::Ready);
    EXPECT_EQ(board.touchPanelState(), lhal::v2::boards::SlotState::NotStarted);
    EXPECT_EQ(board.displayCount(), 1u);
    EXPECT_EQ(board.brightnessCount(), 1u);
    EXPECT_EQ(claimedDmaChannelCount(), 1u);

    // Pin assignments verified on fake GPIO against SDK header literals.
    const auto* pins = fakeGpioPins();
    EXPECT_EQ(pins[kSclk].func, GPIO_FUNC_SPI);
    EXPECT_EQ(pins[kMosi].func, GPIO_FUNC_SPI);
    EXPECT_EQ(pins[kCs].func, GPIO_FUNC_SIO);
    EXPECT_TRUE(pins[kCs].dir_out);
    EXPECT_EQ(pins[kDc].func, GPIO_FUNC_SIO);
    EXPECT_TRUE(pins[kDc].dir_out);
    EXPECT_EQ(pins[kRst].func, GPIO_FUNC_SIO);
    EXPECT_TRUE(pins[kRst].dir_out);
    EXPECT_TRUE(pins[kRst].out_level);
    EXPECT_EQ(pins[kBl].func, GPIO_FUNC_PWM);
    const unsigned int bl_slice = pwm_gpio_to_slice_num(kBl);
    const unsigned int bl_chan  = pwm_gpio_to_channel(kBl);
    EXPECT_TRUE(fakePwmSlices()[bl_slice].enabled);
    EXPECT_EQ(fakePwmSlices()[bl_slice].cc[bl_chan], static_cast<uint16_t>(fakePwmSlices()[bl_slice].top + 1u));
    for (unsigned int p : btn_pins) {
        EXPECT_EQ(pins[p].func, GPIO_FUNC_SIO);
        EXPECT_FALSE(pins[p].dir_out);
        EXPECT_TRUE(pins[p].pull_up);
    }

    // Strict lifecycle order: RST -> init commands -> black clear -> backlight on.
    EXPECT_GT(g_tl.rst_low_seq, 0u);
    EXPECT_LT(g_tl.rst_low_seq, g_tl.rst_high_seq);
    EXPECT_LT(g_tl.rst_high_seq, g_tl.first_cmd_seq);
    EXPECT_LT(g_tl.first_cmd_seq, g_tl.ramwr_seq);
    EXPECT_LT(g_tl.ramwr_seq, g_tl.last_clear_seq);
    EXPECT_LT(g_tl.last_clear_seq, g_tl.bl_on_seq);
    EXPECT_EQ(g_tl.clear_bytes, static_cast<uint32_t>(Board::kScreenW) * Board::kScreenH * 2u);

    // The panel is set up at 8 MHz and drawn at 62.5 MHz.
    EXPECT_EQ(fakeSpiStates()[0].baud_at_first_tx, 8000000u);
    EXPECT_EQ(fakeSpiStates()[0].baudrate, 62500000u);

    // Verify exact PicoSystem SDK command sequence (D/C-tagged).
    const auto cmds = parseSpiCommands(fakeSpiStates()[0].tx_dc_log);
    ASSERT_GE(cmds.size(), 21u);
    EXPECT_EQ(cmds[0].cmd, 0x01u);  // SWRESET
    const size_t after_table = expectCmdTable(cmds, 1u, lhal::v2::boards::pimoroni::kPicoSystemSetupCmds);
    ASSERT_GE(cmds.size(), after_table + 8u);
    EXPECT_EQ(cmds[after_table + 0u].cmd, 0x3Au);  // COLMOD
    EXPECT_EQ(cmds[after_table + 0u].data, (std::vector<uint8_t>{0x55u}));
    EXPECT_EQ(cmds[after_table + 1u].cmd, 0x36u);  // MADCTL
    EXPECT_EQ(cmds[after_table + 1u].data, (std::vector<uint8_t>{0x00u}));
    EXPECT_EQ(cmds[after_table + 2u].cmd, 0x21u);  // INVON
    EXPECT_EQ(cmds[after_table + 3u].cmd, 0x11u);  // SLPOUT
    EXPECT_EQ(cmds[after_table + 4u].cmd, 0x29u);  // DISPON
    EXPECT_EQ(cmds[after_table + 5u].cmd, 0x2Au);  // CASET
    EXPECT_EQ(cmds[after_table + 6u].cmd, 0x2Bu);  // RASET
    EXPECT_EQ(cmds[after_table + 7u].cmd, 0x2Cu);  // RAMWR (black clear)
    EXPECT_EQ(cmds[after_table + 7u].data.size(), static_cast<size_t>(Board::kScreenW) * Board::kScreenH * 2u);
    EXPECT_EQ(cmds[after_table + 7u].data.front(), 0x00u);
    EXPECT_EQ(cmds[after_table + 7u].data.back(), 0x00u);

    // Button bitmask mapping (active-low).
    EXPECT_EQ(board.readButtons(), 0u);
    const uint8_t expected_bits[8] = {
        Board::BtnUp, Board::BtnDown, Board::BtnLeft, Board::BtnRight,
        Board::BtnA,  Board::BtnB,    Board::BtnX,    Board::BtnY,
    };
    for (size_t i = 0u; i < 8u; ++i) {
        fakeGpioPins()[btn_pins[i]].in_level = false;
        EXPECT_EQ(board.readButtons(), expected_bits[i]);
        fakeGpioPins()[btn_pins[i]].in_level = true;
    }
    fakeGpioPins()[Board::kPinBtnUp].in_level = false;
    fakeGpioPins()[Board::kPinBtnA].in_level  = false;
    EXPECT_EQ(board.readButtons(), static_cast<uint8_t>(Board::BtnUp | Board::BtnA));

    // end() turns backlight off and releases all pins + DMA.
    board.end();
    EXPECT_EQ(board.displayCount(), 0u);
    EXPECT_EQ(board.readButtons(), 0u);
    EXPECT_EQ(claimedDmaChannelCount(), 0u);
    EXPECT_FALSE(pins[Board::kPinBl].out_level);
    EXPECT_TRUE(pins[Board::kPinBl].dir_out);  // driven off, not floating
    EXPECT_FALSE(pins[Board::kPinRst].dir_out);
    EXPECT_FALSE(pins[Board::kPinCs].dir_out);
    EXPECT_FALSE(pins[Board::kPinDc].dir_out);
    EXPECT_EQ(pins[Board::kPinSclk].func, GPIO_FUNC_NULL);
    EXPECT_EQ(pins[Board::kPinMosi].func, GPIO_FUNC_NULL);
    for (unsigned int p : btn_pins) {
        EXPECT_FALSE(pins[p].dir_out);
        EXPECT_FALSE(pins[p].pull_up);
    }
}

TEST(PicoSdkBoards, PicoSystemDisplayFailureKeepsBlOffAndButtonsUsable)
{
    using Board = lhal::v2::boards::pimoroni::PicoSystem;
    resetAll(Board::kPinDc, Board::kPinRst, Board::kPinBl, /*enable_i2c_slave=*/false);
    fakeDma().fail_claim = true;

    const unsigned int btn_pins[8] = {
        Board::kPinBtnUp, Board::kPinBtnDown, Board::kPinBtnLeft, Board::kPinBtnRight,
        Board::kPinBtnA,  Board::kPinBtnB,    Board::kPinBtnX,    Board::kPinBtnY,
    };
    for (unsigned int p : btn_pins) {
        fakeGpioPins()[p].in_level = true;
    }

    lhal::v2::Hal hal{};
    ASSERT_TRUE(hal.begin().has_value());
    Board board{};
    ASSERT_TRUE(board.begin(hal).has_value());
    EXPECT_EQ(board.panelState(), lhal::v2::boards::SlotState::Failed);
    EXPECT_EQ(board.displayCount(), 0u);
    EXPECT_FALSE(fakeGpioPins()[Board::kPinBl].out_level);
    EXPECT_EQ(g_tl.bl_on_seq, 0u);

    fakeGpioPins()[Board::kPinBtnY].in_level = false;
    EXPECT_EQ(board.readButtons(), Board::BtnY);
    board.end();
}

TEST(PicoSdkPwmBacklight, LevelsAndTokens)
{
    clockHz() = 125000000u;
    resetTime();
    resetGpio();
    resetPwm();

    lhal::v2::Hal hal{};
    ASSERT_TRUE(hal.begin().has_value());

    lhal::v2::variants::frameworks::picosdk::display::PwmBacklight bl{};
    constexpr unsigned int kPin   = 15u;
    constexpr unsigned int kSlice = 7u;
    constexpr unsigned int kChan  = 1u;
    ASSERT_EQ(bl.begin(hal.Gpio, static_cast<lhal::v2::types::gpio_number_t>(kPin), 20000u, true, 0u), LHAL_IF_V2_OK);

    const auto& s = fakePwmSlices()[kSlice];
    EXPECT_TRUE(s.enabled);
    EXPECT_EQ(s.div_int, 1u);
    EXPECT_EQ(s.div_frac4, 0u);
    EXPECT_EQ(s.top, 6249u);
    EXPECT_EQ(s.cc[kChan], 0u);
    EXPECT_EQ(fakeGpioPins()[kPin].func, GPIO_FUNC_PWM);

    auto h = bl.handle();
    ASSERT_TRUE(h.valid());

    uint16_t got = 0xFFFFu;
    EXPECT_EQ(h.getLevel(got), LHAL_IF_V2_OK);
    EXPECT_EQ(got, 0u);

    // Level 1 must produce a non-zero compare value.
    EXPECT_EQ(h.setLevel(1u), LHAL_IF_V2_OK);
    EXPECT_EQ(s.cc[kChan], 1u);
    EXPECT_EQ(h.getLevel(got), LHAL_IF_V2_OK);
    EXPECT_EQ(got, 1u);

    // Half brightness (32768 / 65535 * 6250 ~= 3125).
    EXPECT_EQ(h.setLevel(32768u), LHAL_IF_V2_OK);
    EXPECT_EQ(s.cc[kChan], 3125u);

    // Full brightness (65535) must equal top + 1 (6250) so there is no narrow off-pulse.
    EXPECT_EQ(h.setLevel(65535u), LHAL_IF_V2_OK);
    EXPECT_EQ(s.cc[kChan], 6250u);

    // Level 0 must be exact 0 (no narrow on-pulse).
    EXPECT_EQ(h.setLevel(0u), LHAL_IF_V2_OK);
    EXPECT_EQ(s.cc[kChan], 0u);

    // Null output pointer in get_level returns INVALID_ARGUMENT.
    EXPECT_EQ(h.ops->get_level(h.ctx, h.token, nullptr), LHAL_IF_V2_INVALID_ARGUMENT);

    // end() invalidates old handle and drives pin off as SIO output.
    bl.end();
    EXPECT_FALSE(bl.handle().valid());
    EXPECT_EQ(h.setLevel(1000u), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(h.getLevel(got), LHAL_IF_V2_CLOSED);
    EXPECT_EQ(fakeGpioPins()[kPin].func, GPIO_FUNC_SIO);
    EXPECT_TRUE(fakeGpioPins()[kPin].dir_out);
    EXPECT_FALSE(fakeGpioPins()[kPin].out_level);

    // Re-begin issues a new token; stale handle stays CLOSED.
    ASSERT_EQ(bl.begin(hal.Gpio, static_cast<lhal::v2::types::gpio_number_t>(kPin), 20000u, true, 65535u),
              LHAL_IF_V2_OK);
    EXPECT_EQ(s.cc[kChan], 6250u);
    EXPECT_EQ(h.setLevel(0u), LHAL_IF_V2_CLOSED);
    bl.end();
}

TEST(PicoSdkPwmBacklight, ActiveLow)
{
    clockHz() = 125000000u;
    resetTime();
    resetGpio();
    resetPwm();

    lhal::v2::Hal hal{};
    ASSERT_TRUE(hal.begin().has_value());

    lhal::v2::variants::frameworks::picosdk::display::PwmBacklight bl{};
    constexpr unsigned int kPin   = 12u;
    constexpr unsigned int kSlice = 6u;
    constexpr unsigned int kChan  = 0u;
    ASSERT_EQ(bl.begin(hal.Gpio, static_cast<lhal::v2::types::gpio_number_t>(kPin), 20000u, false, 0u), LHAL_IF_V2_OK);

    const auto& s = fakePwmSlices()[kSlice];
    EXPECT_EQ(s.top, 6249u);
    // Level 0 (off) for active-low: 100% HIGH (cc = top + 1 = 6250).
    EXPECT_EQ(s.cc[kChan], 6250u);

    auto h = bl.handle();
    EXPECT_EQ(h.setLevel(1u), LHAL_IF_V2_OK);
    EXPECT_EQ(s.cc[kChan], 6249u);

    EXPECT_EQ(h.setLevel(32768u), LHAL_IF_V2_OK);
    EXPECT_EQ(s.cc[kChan], 3125u);

    // Level 65535 (full on) for active-low: 0% HIGH = 100% LOW (cc = 0).
    EXPECT_EQ(h.setLevel(65535u), LHAL_IF_V2_OK);
    EXPECT_EQ(s.cc[kChan], 0u);

    bl.end();
    EXPECT_EQ(s.cc[kChan], 6250u);
    EXPECT_EQ(fakeGpioPins()[kPin].func, GPIO_FUNC_SIO);
    EXPECT_TRUE(fakeGpioPins()[kPin].dir_out);
    EXPECT_TRUE(fakeGpioPins()[kPin].out_level);  // driven HIGH (off)
}

TEST(PicoSdkPwmBacklight, FrequencyCalculation125And150MHzAndInvalid)
{
    resetTime();
    resetGpio();
    resetPwm();

    lhal::v2::Hal hal{};
    ASSERT_TRUE(hal.begin().has_value());
    lhal::v2::variants::frameworks::picosdk::display::PwmBacklight bl{};

    // 125 MHz, 20 kHz -> div = 1.0, wrap = 6249 (exact 20000 Hz).
    clockHz() = 125000000u;
    ASSERT_EQ(bl.begin(hal.Gpio, 12, 20000u, true, 0u), LHAL_IF_V2_OK);
    EXPECT_EQ(fakePwmSlices()[6].div_int, 1u);
    EXPECT_EQ(fakePwmSlices()[6].div_frac4, 0u);
    EXPECT_EQ(fakePwmSlices()[6].top, 6249u);

    // 150 MHz, 20 kHz -> div = 1.0, wrap = 7499 (exact 20000 Hz).
    clockHz() = 150000000u;
    ASSERT_EQ(bl.begin(hal.Gpio, 12, 20000u, true, 0u), LHAL_IF_V2_OK);
    EXPECT_EQ(fakePwmSlices()[6].div_int, 1u);
    EXPECT_EQ(fakePwmSlices()[6].div_frac4, 0u);
    EXPECT_EQ(fakePwmSlices()[6].top, 7499u);

    // 125 MHz, 100 Hz -> fractional divider > 1.0, wrap near max.
    clockHz() = 125000000u;
    ASSERT_EQ(bl.begin(hal.Gpio, 12, 100u, true, 0u), LHAL_IF_V2_OK);
    EXPECT_EQ(fakePwmSlices()[6].div_int, 19u);
    EXPECT_EQ(fakePwmSlices()[6].div_frac4, 2u);
    EXPECT_EQ(fakePwmSlices()[6].top, 65358u);

    // Unachievable frequencies return INVALID_ARGUMENT without disturbing active slice.
    EXPECT_EQ(bl.begin(hal.Gpio, 12, 0u, true, 0u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(bl.begin(hal.Gpio, 12, 1u, true, 0u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(bl.begin(hal.Gpio, 12, 62500001u, true, 0u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(bl.begin(hal.Gpio, 12, 125000000u, true, 0u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(bl.begin(hal.Gpio, -1, 20000u, true, 0u), LHAL_IF_V2_INVALID_ARGUMENT);
    EXPECT_EQ(fakePwmSlices()[6].top, 65358u);

    clockHz() = 0u;
    EXPECT_EQ(bl.begin(hal.Gpio, 12, 20000u, true, 0u), LHAL_IF_V2_INVALID_ARGUMENT);
    clockHz() = 125000000u;
    bl.end();
}

struct FlashCheckState {
    unsigned int pin       = 0u;
    bool active_high       = true;
    bool saw_sio_on        = false;
    bool saw_pwm_func      = false;
    bool pwm_was_off_at_fn = false;
};
FlashCheckState g_flash{};

void onFlashGpioEvent(unsigned int gpio, bool /*is_put*/, bool value, bool dir_out)
{
    if (gpio != g_flash.pin) return;
    if (dir_out && fakeGpioPins()[gpio].func == GPIO_FUNC_SIO && value == g_flash.active_high) {
        g_flash.saw_sio_on = true;
    }
}

void onFlashGpioFunc(unsigned int gpio, gpio_function_t fn)
{
    if (gpio != g_flash.pin || fn != GPIO_FUNC_PWM) return;
    g_flash.saw_pwm_func      = true;
    const auto& s             = fakePwmSlices()[pwm_gpio_to_slice_num(gpio)];
    const unsigned int ch     = pwm_gpio_to_channel(gpio);
    const uint16_t off_cc     = g_flash.active_high ? 0u : static_cast<uint16_t>(s.top + 1u);
    g_flash.pwm_was_off_at_fn = s.enabled && (s.cc[ch] == off_cc);
}

TEST(PicoSdkPwmBacklight, NoStartupFlashBeforeEnable)
{
    for (const bool active_high : {true, false}) {
        clockHz() = 125000000u;
        resetTime();
        resetGpio();
        resetPwm();
        g_flash         = FlashCheckState{15u, active_high, false, false, false};
        gpioEventHook() = &onFlashGpioEvent;
        gpioFuncHook()  = &onFlashGpioFunc;

        lhal::v2::Hal hal{};
        ASSERT_TRUE(hal.begin().has_value());
        lhal::v2::variants::frameworks::picosdk::display::PwmBacklight bl{};
        ASSERT_EQ(bl.begin(hal.Gpio, 15, 20000u, active_high, 0u), LHAL_IF_V2_OK);
        EXPECT_FALSE(g_flash.saw_sio_on);
        EXPECT_TRUE(g_flash.saw_pwm_func);
        EXPECT_TRUE(g_flash.pwm_was_off_at_fn);
        bl.end();
    }
}

TEST(PicoSdkPwmBacklight, EndDoesNotStopSliceOrClobberSiblingChannel)
{
    clockHz() = 125000000u;
    resetTime();
    resetGpio();
    resetPwm();

    // GPIO 12 (slice 6, chan A = 0) shares slice 6 with GPIO 13 (chan B = 1).
    auto& s   = fakePwmSlices()[6];
    s.enabled = true;
    s.cc[1]   = 1234u;

    lhal::v2::Hal hal{};
    ASSERT_TRUE(hal.begin().has_value());
    lhal::v2::variants::frameworks::picosdk::display::PwmBacklight bl{};
    ASSERT_EQ(bl.begin(hal.Gpio, 12, 20000u, true, 0u), LHAL_IF_V2_OK);
    EXPECT_EQ(s.cc[1], 1234u);
    EXPECT_EQ(bl.handle().setLevel(32768u), LHAL_IF_V2_OK);
    EXPECT_EQ(s.cc[0], 3125u);
    EXPECT_EQ(s.cc[1], 1234u);

    bl.end();
    EXPECT_TRUE(s.enabled);
    EXPECT_EQ(s.disable_calls, 0u);
    EXPECT_EQ(s.cc[0], 0u);
    EXPECT_EQ(s.cc[1], 1234u);
    EXPECT_EQ(fakeGpioPins()[12].func, GPIO_FUNC_SIO);
    EXPECT_TRUE(fakeGpioPins()[12].dir_out);
    EXPECT_FALSE(fakeGpioPins()[12].out_level);
}

TEST(PicoSdkPwmBacklight, BeginClearsOnlyItsOwnInversion)
{
    constexpr uint32_t kBoth = PWM_CH0_CSR_A_INV_BITS | PWM_CH0_CSR_B_INV_BITS;
    for (const unsigned int pin : {12u, 13u}) {
        clockHz() = 125000000u;
        resetTime();
        resetGpio();
        resetPwm();
        pwm_hw->slice[6].csr = kBoth;

        lhal::v2::Hal hal{};
        ASSERT_TRUE(hal.begin().has_value());
        lhal::v2::variants::frameworks::picosdk::display::PwmBacklight bl{};
        ASSERT_EQ(bl.begin(hal.Gpio, static_cast<lhal::v2::types::gpio_number_t>(pin)), LHAL_IF_V2_OK);
        EXPECT_EQ(pwm_hw->slice[6].csr, pin == 12u ? PWM_CH0_CSR_B_INV_BITS : PWM_CH0_CSR_A_INV_BITS);
        bl.end();
    }
}

TEST(PicoSdkBoards, StripSessionTwoStripBorrowAndOrderedCommit)
{
    using Board = lhal::v2::boards::pimoroni::PicoSystem;
    resetAll(Board::kPinDc, Board::kPinRst, Board::kPinBl, /*enable_i2c_slave=*/false);

    lhal::v2::Hal hal{};
    ASSERT_TRUE(hal.begin().has_value());
    Board board{};
    ASSERT_TRUE(board.begin(hal).has_value());
    ASSERT_EQ(board.displayCount(), 1u);

    // Test both even (30 strips @ 8 rows) and odd (15 strips @ 16 rows) counts.
    for (const uint16_t strip_rows : {uint16_t{8u}, uint16_t{16u}}) {
        lhal::v2::display::StripSessionConfig cfg{};
        cfg.strip_rows  = strip_rows;
        cfg.pool_blocks = 6u;
        lhal::v2::display::StripSession session{board.display(0u), cfg};
        ASSERT_TRUE(session);

        ASSERT_EQ(session.beginFrame(), LHAL_IF_V2_OK);
        uint16_t committed = 0u;
        uint16_t prev_y    = 0u;
        while (auto top = session.borrow()) {
            if (auto bot = session.borrow()) {
                EXPECT_LT(top.y(), bot.y());
                if (committed > 0u) {
                    EXPECT_GT(top.y(), prev_y);
                }
                ASSERT_EQ(top.commit(), LHAL_IF_V2_OK);
                ASSERT_EQ(bot.commit(), LHAL_IF_V2_OK);
                prev_y = bot.y();
                committed += 2u;
            } else {
                ASSERT_EQ(top.commit(), LHAL_IF_V2_OK);
                prev_y = top.y();
                committed += 1u;
            }
        }
        EXPECT_EQ(committed, session.stripCount());
        EXPECT_EQ(session.endFrame(), LHAL_IF_V2_OK);
        EXPECT_EQ(session.finish(), LHAL_IF_V2_OK);
        EXPECT_EQ(session.lastError(), LHAL_IF_V2_OK);
    }

    board.end();
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
