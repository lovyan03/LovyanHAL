// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_SLAVE_HPP
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_I2C_SLAVE_HPP

#include "../../detail/espidf_version.hpp"
#include "../../../../../hal/i2c/slave.hpp"
#include <atomic>

#include "detail/port_ledger.hpp"

// LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS: opt-in for the native host regression harness
// (test/v2/native_espidf), which supplies a fake soc/soc_caps.h on the include
// path so this backend compiles and runs off-target. See fakes/README.md.
#if defined(ESP_PLATFORM) || defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
#include <soc/soc_caps.h>
#endif
#if defined(ESP_PLATFORM)
// CONFIG_IDF_TARGET_* for the BE-flavor target cross-check below. soc_caps.h
// does not pull sdkconfig.h in, and a guard must not depend on some other
// header having happened to do it first.
#include <sdkconfig.h>
#endif
#if defined(ESP_PLATFORM) && defined(__XTENSA__)
#include <xtensa/config/core-isa.h>
#endif

// The espidf slave backend ships in one of two flavors, selected in this
// priority order (LL > BE):
//   * LL stretch primitive: direct LL control with a real SCL clock stretch, so
//     reads can hold the master while an accessor composes the reply. This avoids
//     the v2 driver's write-then-read 0x85 corruption. Available on every SoC that
//     can report the stretch cause -- as of IDF 5.5/6.0 that is every chip except
//     the classic ESP32 and esp32c2 (s2/s3/c3/c5/c6/c61/h2/p4, plus the h21/h4
//     previews). The classic ESP32 has no slave stretch
//     (i2c_ll_slave_enable_scl_stretch is a no-op there); esp32c2 has no I2C slave
//     at all. The list is informational -- selection reads the capability macro.
//   * BE (best-effort) LL primitive: same direct LL control as the stretch
//     flavor, but for SoCs that cannot report a stretch cause (classic ESP32).
//     Without a hold, RX/TX are serviced best-effort from the ISR.
// There is no third, driver-based flavor: ESP-IDF's v2 callback slave driver
// cannot report the ordered facts every remaining lifecycle needs (read STOP,
// real TX count, repeated-START reason), so a SoC that supports neither direct
// flavor declares no I2C slave at all instead of exposing a bus whose init
// always fails. Should a future IDF callback API supply those facts, that
// decision is worth revisiting -- see spec/design/i2c_slave.md.
//
// The LL path is written against the i2c_ll_* helpers (which abstract the
// SoC-specific register layout) plus a handful of portable direct pokes, so it
// compiles on all stretch-cause SoCs. It needs three headers that are not present
// on every SoC/IDF combo, so each is guarded with __has_include rather than an
// explicit SoC list -- the capability + header probes self-select the SoCs the
// code can actually build on:
//   * soc/i2c_periph.h  -- i2c_periph_signal for the SCL-output-route fix.
//                          IDF 6 relocated it to hal/i2c_periph.h (esp_hal_i2c),
//                          so both spellings are probed (see the header-spelling
//                          selector below); requiring only the soc/ spelling made
//                          every IDF 6 target silently fall out of the LL flavors.
//   * soc/i2c_struct.h  -- the few portable direct-poke fields
//   * hal/i2c_ll.h      -- the i2c_ll_* helpers (absent on preview targets that
//                          ship no I2C HAL yet, e.g. esp32h4 in IDF 5.5, which
//                          also reports no I2C slave capability there)
// A probe that silently evaluates false costs the whole slave role, so the
// no-flavor outcome is asserted rather than assumed: see the fallback guard
// below, which fails the build when a SoC declares an I2C slave yet neither
// flavor is selected.
// CI coverage: the routine gate compiles esp32/s3/c6 as an ESP-IDF component on
// the first and last release of each IDF major (5.0 builds c3 in place of c6) and
// on Arduino-ESP32 3.0.0 / latest; the full matrix builds all 10 official chips
// on release-v5.5 AND release-v6.0, plus the preview SoCs h21/h4 on v6.0 (h4 takes the LL flavor
// there -- IDF 6.0 is the first generation shipping its I2C HAL). A green build
// is not proof the flavor was selected, so the component lane also asserts that
// LHAL still references i2c_periph_signal on every target whose ESP-IDF release meets the slave floor.
// HW validation: the LL flavor is bench-accepted on s3, c6, h2, c61 and p4
// (solo + multi-slave), with the wire-level master sweep run on s3; the BE flavor
// is bench-accepted on the classic ESP32 against its own recorded baseline. s2,
// c3 and c5 remain compile-verified only, as do the previews, and no target has
// been bench-tested under an IDF 6.0 build.
// LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS forces the LL-path probe here too: the harness
// supplies fake soc/i2c_periph.h, soc/i2c_struct.h and hal/i2c_ll.h headers,
// so the __has_include probes below resolve the same way they would on a
// real stretch-cause SoC.
#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
#define LHAL_DETAIL_ESPIDF_I2C_SLAVE_LL_HEADERS_USABLE_ 1
#elif defined(ESP_PLATFORM) && defined(CONFIG_IDF_TARGET_ESP32) && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
#define LHAL_DETAIL_ESPIDF_I2C_SLAVE_LL_HEADERS_USABLE_ 1
#elif defined(ESP_PLATFORM) && !defined(CONFIG_IDF_TARGET_ESP32) && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
#define LHAL_DETAIL_ESPIDF_I2C_SLAVE_LL_HEADERS_USABLE_ 1
#else
// Older ESP-IDF releases cannot build either direct flavor, so no LL slave
// backend is exposed there; the other ESP-IDF backends (I2C master included)
// remain usable. Floors measured by compiling the component on the latest patch
// of each release branch:
//   * ESP-IDF 5.0 / 5.1: hal/i2c_ll.h is not C++-compatible on the classic
//     ESP32 (volatile anonymous-union copies, implicit integer-to-enum
//     conversions), and 5.1 also lacks PERIPH_RCC_ATOMIC and several
//     i2c_ll_* helpers both flavors call.
//   * ESP-IDF 5.2 / 5.3: the classic ESP32 (BE flavor) builds, but the
//     stretch-cause SoCs do not: soc_caps.h does not yet declare
//     SOC_I2C_SLAVE_CAN_GET_STRETCH_CAUSE on esp32s3 (the probe would fall to BE
//     and trip the target cross-check below), and i2c_ll_slave_set_stretch_protect_num
//     / i2c_ll_slave_get_read_write_status are missing on esp32c6. The LL flavor
//     therefore starts at 5.4.
// An earlier single 5.1 floor was never compiled between 5.0 and 5.5 and did not
// build on 5.1-5.3; it surfaced once CI compiled Arduino-ESP32 3.0.0, which
// bundles ESP-IDF 5.1.
#define LHAL_DETAIL_ESPIDF_I2C_SLAVE_LL_HEADERS_USABLE_ 0
#endif

// i2c_periph.h spelling selector. Up to IDF 5.x the shared signal table lives in
// soc/i2c_periph.h; IDF 6.0 moved it into the new esp_hal_i2c component as
// hal/i2c_periph.h. The value (not just a yes/no) is what slave.inl includes, so
// the probe and the include can never drift apart.
//   0 = absent   1 = soc/ spelling (IDF <= 5.x)   2 = hal/ spelling (IDF >= 6.0)
#if __has_include(<soc/i2c_periph.h>)
#define LHAL_DETAIL_ESPIDF_I2C_PERIPH_HEADER_ 1
#elif __has_include(<hal/i2c_periph.h>)
#define LHAL_DETAIL_ESPIDF_I2C_PERIPH_HEADER_ 2
#else
#define LHAL_DETAIL_ESPIDF_I2C_PERIPH_HEADER_ 0
#endif

#if (defined(ESP_PLATFORM) || defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)) &&           \
    LHAL_DETAIL_ESPIDF_I2C_SLAVE_LL_HEADERS_USABLE_ &&                                       \
    (defined(SOC_I2C_SLAVE_CAN_GET_STRETCH_CAUSE) && SOC_I2C_SLAVE_CAN_GET_STRETCH_CAUSE) && \
    LHAL_DETAIL_ESPIDF_I2C_PERIPH_HEADER_ && __has_include(<soc/i2c_struct.h>) && __has_include(<hal/i2c_ll.h>)
#define LHAL_ESPIDF_I2C_SLAVE_LL 1
#else
#define LHAL_ESPIDF_I2C_SLAVE_LL 0
#endif

// BE (best-effort) flavor: no clock-stretch capability (classic ESP32), but the
// same i2c_ll_* headers as the LL path are available, so the backend still
// drives the peripheral directly instead of falling back to the v2 driver.
// i2c_ll_slave_enable_scl_stretch / i2c_ll_slave_clear_stretch etc. are no-ops
// on these SoCs -- see ESP32_I2C_slave_example's I2C_SLAVE_HAS_STRETCH gate for
// the reference behavior this flavor reproduces.
//
// "Cannot report a stretch cause" is spelled as the ABSENCE of the capability
// macro, never as a defined-and-false value: soc_caps.h documents that
// convention at the top of the file -- a false capability is "not define
// anything at all", because `#ifdef x` would be true even for `#define x 0`.
// No soc_caps.h ever writes SOC_I2C_SLAVE_CAN_GET_STRETCH_CAUSE 0, so requiring
// an explicit false here leaves the classic ESP32 with no flavor at all.
// Reading absence has its own hazard -- a renamed capability macro also reads as
// "no stretch" -- and that is closed by the target cross-check below, which
// spends a signal independent of this macro. Stating the term positively (rather
// than resting on `!LHAL_ESPIDF_I2C_SLAVE_LL`) also keeps a moved *header* from
// quietly turning a stretch-capable SoC into a BE build: there, this term stays
// false and the no-flavor guard fires instead.
#if !LHAL_ESPIDF_I2C_SLAVE_LL && (defined(ESP_PLATFORM) || defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)) &&     \
    LHAL_DETAIL_ESPIDF_I2C_SLAVE_LL_HEADERS_USABLE_ && (defined(SOC_I2C_SUPPORT_SLAVE) && SOC_I2C_SUPPORT_SLAVE) && \
    !(defined(SOC_I2C_SLAVE_CAN_GET_STRETCH_CAUSE) && SOC_I2C_SLAVE_CAN_GET_STRETCH_CAUSE) &&                       \
    LHAL_DETAIL_ESPIDF_I2C_PERIPH_HEADER_ && __has_include(<soc/i2c_struct.h>) && __has_include(<hal/i2c_ll.h>)
#define LHAL_ESPIDF_I2C_SLAVE_LL_BE 1
#else
#define LHAL_ESPIDF_I2C_SLAVE_LL_BE 0
#endif

// Fallback guard. Both flavor gates above are conjunctions of vendor header
// probes, and a vendor header that moves turns one term false without any other
// symptom: the build stays green and the SoC just stops offering an I2C slave.
// That is exactly how the IDF 6.0 relocation of i2c_periph.h took the slave role
// away from every IDF 6 target unnoticed. So state the invariant instead of
// trusting it -- when the SoC itself declares an I2C slave and the IDF is new
// enough for the LL headers, one of the two direct flavors MUST have been
// selected. Measured to hold for every target LHAL builds: v5.5 and v6.0 both
// pick LL on the stretch-cause SoCs and BE on the classic ESP32, while esp32c2
// declares no I2C slave at all (guard is vacuous) and esp32h4 on v5.x is rejected earlier by the version #error in
// espidf_version.hpp. ESP-IDF releases below the per-target floors (5.2 on the classic ESP32, 5.4 elsewhere) are
// excluded by the LL-headers gate, not by this one.
//
// A consumer that does not use the I2C slave should not be blocked by a vendor
// reshuffle, so the guard has an explicit opt-out: define
// LHAL_CONFIG_ESPIDF_I2C_SLAVE_ALLOW_NO_BACKEND=1 to build without any slave
// backend. That is a deliberate, greppable choice rather than a silent one.
#ifndef LHAL_CONFIG_ESPIDF_I2C_SLAVE_ALLOW_NO_BACKEND
#define LHAL_CONFIG_ESPIDF_I2C_SLAVE_ALLOW_NO_BACKEND 0
#endif
#if (defined(ESP_PLATFORM) || defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)) &&                                  \
    LHAL_DETAIL_ESPIDF_I2C_SLAVE_LL_HEADERS_USABLE_ && (defined(SOC_I2C_SUPPORT_SLAVE) && SOC_I2C_SUPPORT_SLAVE) && \
    !(LHAL_ESPIDF_I2C_SLAVE_LL || LHAL_ESPIDF_I2C_SLAVE_LL_BE) && !LHAL_CONFIG_ESPIDF_I2C_SLAVE_ALLOW_NO_BACKEND
#error \
    "LHAL: this SoC declares SOC_I2C_SUPPORT_SLAVE, but neither direct I2C slave flavor was selected -- one" \
    " of soc|hal/i2c_periph.h, soc/i2c_struct.h or hal/i2c_ll.h is missing under a spelling LHAL probes."    \
    " A vendor header most likely moved; fix the probes in this file. To build without an I2C slave backend," \
    " define LHAL_CONFIG_ESPIDF_I2C_SLAVE_ALLOW_NO_BACKEND=1."
#endif

// Second half of the same invariant: not just "a flavor was selected" but "the
// right one". BE is chosen from the ABSENCE of SOC_I2C_SLAVE_CAN_GET_STRETCH_CAUSE,
// and absence is exactly what a renamed or relocated capability macro also looks
// like -- so the flavor gate cannot audit itself here, and the guard above stays
// silent because `LL || LL_BE` is still true. Half of such a downgrade is loud
// (requesting TxUnderrun::Stretch starts failing init), but the other half is
// not: SlaveRxBackPressure simply stops being declared, which nothing notices
// until a wire-level regression on hardware.
//
// So cross-check the outcome against a signal that does not involve that macro
// at all: which chip this is. Every slave-capable SoC except the classic ESP32
// reports a stretch cause and must take the LL flavor, so any other target
// landing on BE means the probe stopped working rather than that the silicon
// lost its stretch. The list is the guard's whole content and is meant to be
// edited when Espressif ships another stretch-less slave-capable SoC.
#if LHAL_ESPIDF_I2C_SLAVE_LL_BE && defined(ESP_PLATFORM) && !defined(CONFIG_IDF_TARGET_ESP32)
#error \
    "LHAL: the I2C slave took the best-effort (BE) flavor on a target other than the classic ESP32. BE is"  \
    " selected when the SoC reports no SOC_I2C_SLAVE_CAN_GET_STRETCH_CAUSE, so that capability macro was"    \
    " most likely renamed or moved and this stretch-capable SoC silently stopped declaring"                  \
    " SlaveRxBackPressure -- fix the LL probes in this file. If this genuinely is a new stretch-less"         \
    " slave-capable SoC, add its CONFIG_IDF_TARGET_* to the target list on this guard."
#endif

// IDF 5.4 renamed the two FIFO setup helpers used by both direct backends.
// The host harness models the current spelling and deliberately has no
// esp_idf_version.h, so keep its selection explicit instead of evaluating an
// undefined ESP_IDF_VERSION_VAL() in native tests.
#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
#define LHAL_DETAIL_ESPIDF_I2C_SLAVE_LL_V54_API_ 1
#elif defined(ESP_PLATFORM) && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
#define LHAL_DETAIL_ESPIDF_I2C_SLAVE_LL_V54_API_ 1
#else
#define LHAL_DETAIL_ESPIDF_I2C_SLAVE_LL_V54_API_ 0
#endif

// IRAM placement for the LL stretch ISR path. By default the I2C-slave ISR and
// every function/datum it reaches live in IRAM, so the slave keeps answering its
// clock-stretched master even while the flash cache is disabled (an OTA / NVS /
// SPIFFS write running on another task). That robustness costs ~1-2 KB of IRAM.
// A build that never writes flash while the I2C slave is active can reclaim it by
// defining LHAL_CONFIG_ESPIDF_I2C_SLAVE_IRAM_ISR=0: that drops both the ESP_INTR_FLAG_IRAM
// registration and the IRAM_ATTR on the ISR-reachable functions. The trade-off is
// that an interrupt arriving during a flash-cache-disabled window is deferred,
// which can stall (or time out) the master mid-transaction. Default on = safe; the
// I2C slave is clocked by an external master, so a deferred ISR strands the bus.
//
// LHAL_DETAIL_I2C_SLAVE_ISR_IRAM_ is the attribute applied to every function reachable
// from the LL/BE ISRs (declared once, honored at the definition). It is empty unless
// one of the direct flavors is active AND the option is on, so opt-out builds carry
// no needless IRAM. LHAL_DETAIL_I2C_SLAVE_ISR_INTR_FLAGS_ matches it for the
// esp_intr_alloc() call.
#ifndef LHAL_CONFIG_ESPIDF_I2C_SLAVE_IRAM_ISR
#define LHAL_CONFIG_ESPIDF_I2C_SLAVE_IRAM_ISR 1
#endif

// The bridge needs ISR-safe, bounded 32-bit atomics rather than the stricter
// ISO meaning of lock-free. ESP-IDF supplies interrupt-masked __atomic_*_4
// helpers on single-core chips without native atomics (for example S2/C3).
// Multi-core chips must have a real CAS instruction; an interrupt mask on one
// core cannot serialize the other core. When the ISR itself is cache-safe, the
// single-core fallback functions must also be linked into IRAM.
#if defined(ESP_PLATFORM) && (LHAL_ESPIDF_I2C_SLAVE_LL || LHAL_ESPIDF_I2C_SLAVE_LL_BE)
#if SOC_CPU_CORES_NUM > 1
#if defined(__XTENSA__)
static_assert(XCHAL_HAVE_S32C1I == 1, "multi-core I2C slave queue requires native 32-bit atomics");
#elif defined(__riscv)
#if !defined(__riscv_atomic) || __riscv_atomic != 1
#error "multi-core I2C slave queue requires the RISC-V atomic extension"
#endif
#else
#error "multi-core I2C slave queue atomic capability is unknown"
#endif
#elif (defined(__XTENSA__) && XCHAL_HAVE_S32C1I == 1) || \
    (defined(__riscv) && defined(__riscv_atomic) && __riscv_atomic == 1)
// A single core with native 32-bit atomics does not call libc fallback helpers.
#elif LHAL_CONFIG_ESPIDF_I2C_SLAVE_IRAM_ISR && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
// IDF 5.4 places stdatomic in the noflash section unconditionally. IDF 5.5
// introduced this Kconfig switch, so only newer fallback builds must require it.
#if !defined(CONFIG_LIBC_MISC_IN_IRAM) || !CONFIG_LIBC_MISC_IN_IRAM
#error "single-core IRAM I2C slave queue requires CONFIG_LIBC_MISC_IN_IRAM"
#endif
#endif
#elif defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
static_assert(__atomic_always_lock_free(sizeof(uint32_t), nullptr),
              "host I2C slave harness requires lock-free 32-bit atomics");
#endif

#if (LHAL_ESPIDF_I2C_SLAVE_LL || LHAL_ESPIDF_I2C_SLAVE_LL_BE) && LHAL_CONFIG_ESPIDF_I2C_SLAVE_IRAM_ISR
#include <esp_attr.h>
#define LHAL_DETAIL_I2C_SLAVE_ISR_IRAM_       IRAM_ATTR
#define LHAL_DETAIL_I2C_SLAVE_ISR_INTR_FLAGS_ (ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL3)
#else
#define LHAL_DETAIL_I2C_SLAVE_ISR_IRAM_
#define LHAL_DETAIL_I2C_SLAVE_ISR_INTR_FLAGS_ (ESP_INTR_FLAG_LEVEL3)
#endif

#define LHAL_DETAIL_I2C_SLAVE_QUEUE_ISR_INLINE_ __attribute__((always_inline))
#include "detail/slave_queue_bridge.hpp"
#undef LHAL_DETAIL_I2C_SLAVE_QUEUE_ISR_INLINE_
#include "detail/slave_tx_ledger.hpp"

// LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS: body gate opens for the host harness too (the
// class itself is unchanged; only fake headers stand in for the real SDK).
#if (defined(ESP_PLATFORM) || defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)) && \
    (LHAL_ESPIDF_I2C_SLAVE_LL || LHAL_ESPIDF_I2C_SLAVE_LL_BE)

#include <esp_intr_alloc.h>
#include <hal/i2c_ll.h>
#include <hal/i2c_types.h>
#include <soc/i2c_struct.h>

// HP I2C hardware FIFO depth. IDF <= 5.x publishes it in soc/soc_caps.h as
// SOC_I2C_FIFO_LEN; IDF 6.0 moved it into the per-target hal/i2c_ll.h as
// I2C_LL_FIFO_LEN. Both name the same HP FIFO. The slave never drives an LP
// port (LP_I2C is master-only here), so the LP-only I2C_LL_LP_FIFO_LEN spelling
// some SoCs also publish is deliberately not consulted.
#if defined(SOC_I2C_FIFO_LEN)
#define LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ SOC_I2C_FIFO_LEN
#elif defined(I2C_LL_FIFO_LEN)
#define LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_ I2C_LL_FIFO_LEN
#else
#error "espidf I2C slave: neither SOC_I2C_FIFO_LEN nor I2C_LL_FIFO_LEN is available"
#endif
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

namespace lhal::v2::i2c {

class SlaveBus_espidf : public i2c::ISlaveBus {
public:
    SlaveBus_espidf() = default;
    ~SlaveBus_espidf() override
    {
        (void)teardownBackend(/*wait_task_forever=*/true);
    }

    result_t<void> init(const i2c::SlaveBusConfig& cfg) override;
    result_t<void> close(void)
    {
        return bus::IBus::close();
    }
    types::backend_kind_t backendKind(void) const override
    {
        return types::backend_kind_t::Hardware;
    }
    const char* backendName(void) const override
    {
        return "espidf";
    }
    int8_t controllerId(void) const override
    {
        return _config.controller;
    }
    bus::BusCapabilities capabilities(void) const override
    {
        auto builder = bus::detail::BusCapabilitiesBuilder{bus::IBus::capabilities()};
        builder.enable(bus::BusFeature::SlaveByteTx).enable(bus::BusFeature::SlaveByteRx);
#if LHAL_ESPIDF_I2C_SLAVE_LL
        builder.enable(bus::BusFeature::ClockStretch, _config.tx_underrun.mode == i2c::TxUnderrun::Stretch);
        // The RX hold machine (RX_FULL stretch) prevents overrun regardless of
        // the lifecycle in use, so the guarantee is unconditional for LL.
        builder.enable(bus::BusFeature::SlaveRxBackPressure);
#endif
        builder.enable(bus::BusFeature::IsrRegMap);
        return builder.build();
    }
    bool isBroken(void) const override
    {
        return bus::IBus::isBroken() || __atomic_load_n(&_queued_broken, __ATOMIC_ACQUIRE) != 0;
    }
    service::IService* service() override
    {
        return nullptr;
    }
    // Event-driven consumer wait: block the calling consumer task on a
    // notification the ISR gives on any RX/TX/STOP activity, so a custom loop
    // resumes promptly. Overrides the base 1 ms poll.
    result_t<bool> waitForActivity(bus::IAccessor* owner, bus::Wait wait) override;

    void notifyOperationActivity(bus::IAccessor* owner) override;
#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_QUEUE_RX_BACKPRESSURE) && LHAL_TEST_ESPIDF_I2C_SLAVE_QUEUE_RX_BACKPRESSURE && \
    LHAL_ESPIDF_I2C_SLAVE_LL
    bool testRxBackpressureHeld();
#endif
#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
    void testHoldQueuedWorkerSession();
    void testFailNextQueuedBeginWithHeldWorker();
    void testFailNextQueuedRxCommit();
    void testRunWorkerDuringQueuedEnd();
    void testReleaseHeldQueuedWorkerSession();
    void testStallResponderTaskStop(bool stall);
    bool testQueuedEndpointsDetached() const;
    bool testQueuedProducerTaskPresent() const;
#endif

    // ISR register-map fast path (see i2c::ISlaveBus::bindIsrRegMap): both LL
    // flavors serve a bound register map straight from the ISR with one shared
    // engine (drainRxRegMap/fillTxRegMap/rebuildTxRegMap below). The flavor
    // difference collapses to whether HW clock stretch absorbs ISR latency (LL)
    // or the engine is pure best-effort (BE).
    result_t<void> bindIsrRegMap(bus::IAccessor* owner, IsrRegMapBinding* binding) override;
    void unbindIsrRegMap(IsrRegMapBinding* binding) override;

protected:
    result_t<void> beginOperationBackend(bus::OperationContext<i2c::SlaveAccessConfig>& context) override;
    bus::EndResult endOperationBackend(bus::OperationContext<i2c::SlaveAccessConfig>& context,
                                       const bus::OperationRuntime& close_budget) override;
    bus::CloseOutcome closeBackend(void) override
    {
        return teardownBackend();
    }

private:
    bus::CloseOutcome teardownBackend(bool wait_task_forever = false);
    result_t<void> resetForInitialization(void);

    // ---- Shared task / notification machinery (HW independent) -------------
    static void taskThunk(void* arg);

    void resetStateLocked();
    // notifyTaskFromISR is reached from the LL/BE ISRs. Must run with _mux held
    // (called under portENTER_CRITICAL_ISR(&_mux) from handleIsr), which
    // serializes against stopResponderTask() clearing _task before vTaskDelete.
    // With ESP_INTR_FLAG_IRAM that call chain must be in IRAM, so it carries
    // the ISR-IRAM attribute (empty on opt-out builds).
    void LHAL_DETAIL_I2C_SLAVE_ISR_IRAM_ notifyTaskFromISR(bool& task_woken);
    // Wake the consumer parked in waitForActivity on RX/TX/STOP activity.
    // Reached from the LL/BE ISRs, so it carries the ISR-IRAM attribute.
    void LHAL_DETAIL_I2C_SLAVE_ISR_IRAM_ notifyConsumerFromISR(bool& task_woken);
    // Publish caller-visible queued progress only after the worker has applied
    // it to the caller-owned queue. This ordering prevents a producer from
    // waking against stale writable()/readable() state and missing the real
    // transition that follows.
    void notifyConsumerFromTask();
    void notifyTaskFromTask();
    bool stopResponderTask(bool wait_forever = false);
    void detachQueuedEndpoints();
    void requestTaskLoop();
    result_t<void> stopQueuedProducerAndQuiesce(uint32_t generation);
    // Declared here, not per flavor, because one definition serves both: these
    // three were byte-identical in the LL and BE bodies. restorePins touches
    // only the recorded pins; isrThunk only forwards to the flavor's
    // handleIsr(); processQueuedWorker is bridge/ledger/accessor bookkeeping
    // whose single hardware step is the per-flavor resumeQueuedHardwareFromTask.
    void restorePins();
    static void LHAL_DETAIL_I2C_SLAVE_ISR_IRAM_ isrThunk(void* arg);
    void processQueuedWorker();

    // Shared init steps, also one definition for both flavors. Both bring the
    // peripheral up with the same register sequence; the four things that do
    // differ (RX water mark, the LL-only stretch enable, the armed interrupt
    // baseline, the per-flavor state each resets under _mux) stay visible at each
    // flavor's call site. See the definitions in slave.inl.
    bool initStartResponderTask();
    ::i2c_dev_t* initBringUpHardware(const i2c::SlaveBusConfig& cfg, int8_t controller_port, uint8_t rx_full_thr);

    ::TaskHandle_t _task = nullptr;
    // Wakes the consumer (the app task blocked in waitForActivity) on RX/TX/STOP
    // activity, so it drains without a fixed poll delay. A DEDICATED binary semaphore --
    // not the consumer task's direct notification -- so it never collides with an
    // app that uses xTaskNotify on its own task (any notification index): the prior
    // direct-notify design raced (lost / spurious wakeups) against such an app. Created
    // during init, before wire acceptance can produce the first activity, and lives for
    // the bus lifetime; a give is therefore latched even when the first wait starts after
    // the master transaction. Independent of
    // CONFIG_FREERTOS_TASK_NOTIFICATION_ARRAY_ENTRIES (which defaults to 1, so a
    // dedicated notification index is not available without a non-default config).
    ::SemaphoreHandle_t _consumer_sem = nullptr;
    ::StaticSemaphore_t _consumer_sem_buf;
    ::portMUX_TYPE _mux              = portMUX_INITIALIZER_UNLOCKED;
    uint32_t _task_notify_inflight   = 0;
    uint32_t _queued_worker_inflight = 0;
    bool _task_stop                  = false;
    bool _task_running               = false;

    // ---- ISR register-map fast-path engine (shared by LL and BE) -----------
    // While _isr_binding is non-null, the streaming RX/TX helpers are bypassed:
    // RX bytes are interpreted directly as pointer/register data
    // (drainRxRegMapLocked), and the TX FIFO is kept pre-composed straight
    // from the binding's reg_file/on_read (fillTxRegMapLocked /
    // rebuildTxRegMapLocked). This answers a
    // repeated-START read inside the microsecond window a task-context loop
    // cannot meet; on BE (no stretch) the engine is the only way to make that
    // window at all, on LL the stretch causes additionally absorb ISR latency
    // as a HW safety net. One shared implementation -- the engine touches only
    // _hw/_isr_binding and byte-identical duplication would double its IRAM
    // footprint.
    //
    // Drain RX-FIFO bytes directly into the bound register map: the first byte
    // of each transaction sets _isr_binding->pointer and recomposes the TX FIFO
    // right there (pre-write compose -- the RegMap user contract), subsequent
    // bytes store via regMapWriteByte (auto-increment, firing onWrite) without
    // recomposing. No back-pressure and no intermediate ring involvement.
    // Must run with _mux held.
    void LHAL_DETAIL_I2C_SLAVE_ISR_IRAM_ drainRxRegMapLocked(uint32_t count);
    // Fill the TX FIFO's free space from the bound register map starting at
    // _isr_binding->pointer + tx_offset (auto-increment, 8-bit wrap, via
    // regMapReadByte). Unlike the streaming refill there is no underrun case --
    // the reply IS the register map, so there is always a next byte. Must run
    // with _mux held.
    void LHAL_DETAIL_I2C_SLAVE_ISR_IRAM_ fillTxRegMapLocked();
    // Discard whatever the TX FIFO holds and refill it from the register map at
    // the current pointer (offset 0), run when the pointer byte arrives
    // (pre-write compose, inside drainRxRegMapLocked) or a fresh transaction
    // starts (every STOP / a fresh bind) -- never on data bytes, which would
    // leak same-transaction writes into the reply. A no-op before init()
    // (_hw == nullptr). Must run with _mux held.
    void LHAL_DETAIL_I2C_SLAVE_ISR_IRAM_ rebuildTxRegMapLocked();

    // The single mutable ISR regmap binding slot (see ISlaveBus::bindIsrRegMap's
    // ownership contract): null when no accessor is bound. reg_file/on_read/
    // on_write and the wire-side pointer state all live in the pointee, which is
    // owned by the accessor that bound it -- this backend never allocates or
    // copies it. `_isr_binding_owner` records the accessor the bind was made
    // for (may be null for standalone binds).
    IsrRegMapBinding* _isr_binding     = nullptr;
    bus::IAccessor* _isr_binding_owner = nullptr;

    // RegMap operation lifecycle: the Access-scoped form of the fast path,
    // dispatched from begin/endOperationBackend when the beginning accessor
    // owns the live binding. No bridge/worker/queue -- the ISR serves the
    // register map directly; the operation only quiesces, arms and parks the
    // address comparator with the same fence idioms as the byte-queue
    // lifecycle. `_regmap_active` is the end-side dispatch key.
    result_t<void> beginRegMapOperationBackend(bus::OperationContext<i2c::SlaveAccessConfig>& context);
    bus::EndResult endRegMapOperationBackend(bus::OperationContext<i2c::SlaveAccessConfig>& context,
                                             const bus::OperationRuntime& close_budget);
    bool _regmap_active = false;

    // Shared end-path quiesce protocol (all four end paths: LL/BE x
    // regmap/byte-queue). After the caller parked the comparator behind the
    // 10-bit fence, wait the in-flight wire transaction out within the
    // operation budget. Returns true when the wire never went idle -- the
    // caller escalates to the hard stop. Runs OUTSIDE the mux (it sleeps).
    bool waitBusIdleWithinBudget(const bus::OperationRuntime& close_budget);
    // Hard-stop escalation, mux held: kill the controller clock so the ISR is
    // provably dead and fence the backend broken until close()/re-init (the
    // persistent-broken contract shared by every lifecycle).
    void killControllerClockAndFenceLocked();

    // ---- HW-facing layer (path specific) -----------------------------------
    // Both direct flavors dispatch interrupts through the same entry point.
    void LHAL_DETAIL_I2C_SLAVE_ISR_IRAM_ handleIsr();
#if LHAL_ESPIDF_I2C_SLAVE_LL
    // ESP32-S3 (and SoCs with stretch-cause): direct LL control. The ISR stages
    // RX/TX events through _queued_bridge; on a read stretch it loads from the
    // bridge immediately when available, otherwise wakes the responder task to
    // refill and release the stretch via resumeQueuedHardwareFromTask().
    void LHAL_DETAIL_I2C_SLAVE_ISR_IRAM_ enterTxHoldFromIsrLocked(bool& task_woken, bool address_read);
    // Write-direction back-pressure: assert HoldKind::rx_full and MASK the stretch +
    // RX-water-mark interrupts without clearing the physical hold. reserve_tail says
    // the eventual drain must leave one complete HW FIFO plus one event slot unused,
    // so a later STOP tail always has backend-owned storage.
    void LHAL_DETAIL_I2C_SLAVE_ISR_IRAM_ enterRxHoldFromIsrLocked(bool reserve_tail);
    uint32_t LHAL_DETAIL_I2C_SLAVE_ISR_IRAM_ clearHoldLocked();
    void LHAL_DETAIL_I2C_SLAVE_ISR_IRAM_ enableMaskedInterrupts(uint32_t mask);
#endif
    // Task-side queue progress resumes the selected flavor's hardware path.
    void resumeQueuedHardwareFromTask();
#if LHAL_ESPIDF_I2C_SLAVE_LL
    bool LHAL_DETAIL_I2C_SLAVE_ISR_IRAM_ handleQueuedIsrLocked(::i2c_dev_t* hw, uint32_t ints, uint32_t rx,
                                                               bool is_read, bool& task_woken);
#elif LHAL_ESPIDF_I2C_SLAVE_LL_BE
    // Classic ESP32 (no stretch-cause), still LL-direct: the ISR services RX/TX
    // every water-mark/STOP interrupt instead of holding the master under a
    // stretch. To avoid the level-type TX water-mark interrupt re-firing while
    // nothing is being read (there is no hold to prevent it from spinning), the
    // TX FIFO is kept fully topped up (real reply bytes, else tx_fill_byte)
    // after every STOP -- so it only drops back below the threshold while a
    // read is genuinely draining it. See ESP32_I2C_slave_example's
    // I2C_SLAVE_HAS_STRETCH=0 path for the reference this flavor is based on.
    bool LHAL_DETAIL_I2C_SLAVE_ISR_IRAM_ handleQueuedBeIsrLocked(::i2c_dev_t* hw, uint32_t ints, uint32_t rx,
                                                                 bool& task_woken);
#endif

    // Hardware identity is shared by both direct flavors.
    ::i2c_dev_t* _hw      = nullptr;
    ::intr_handle_t _intr = nullptr;
    int8_t _port          = -1;
    int _pin_scl          = -1;
    int _pin_sda          = -1;

#if LHAL_ESPIDF_I2C_SLAVE_LL
    enum class HoldKind : uint8_t{none, address_read, tx_empty, rx_full};
    HoldKind _hold_kind               = HoldKind::none;
    ::TickType_t _tx_hold_started     = 0;
    uint32_t _masked_intrs            = 0;
    uint32_t _baseline_intrs          = 0;
    bool _rx_hold_reserve_tail        = false;
    bool _queued_tx_boundary_required = false;
#endif

    // Queue transport and lifecycle accounting are flavor-independent.
    static constexpr size_t kQueuedEventCapacity = 64;
    static constexpr size_t kQueuedRxCapacity    = 128;
    static constexpr size_t kQueuedTxCapacity    = 128;
    using QueuedBridge = detail::SlaveQueueBridge<kQueuedEventCapacity, kQueuedRxCapacity, kQueuedTxCapacity>;
    QueuedBridge _queued_bridge{};
    detail::SlaveTxLedger<LHAL_DETAIL_I2C_SLAVE_FIFO_LEN_> _queued_tx_ledger{};
    SlaveAccessor* _queued_accessor                                = nullptr;
    bus::OperationContext<i2c::SlaveAccessConfig>* _queued_context = nullptr;
    uint32_t _queued_generation                                    = 0;
    size_t _queued_copied_unique                                   = 0;
    size_t _queued_popped_confirmed                                = 0;
    bool _queued_active                                            = false;
#if LHAL_ESPIDF_I2C_SLAVE_LL_BE
    bool _queued_be_reload_pending = false;
    bool _queued_closing           = false;
#endif
    uint32_t _queued_broken      = 0;
    uint32_t _queued_dropped_rx  = 0;
    uint32_t _queued_worker_runs = 0;
#if defined(LHAL_TEST_ESPIDF_I2C_SLAVE_HOST_HARNESS)
    QueuedBridge::WorkerSession* _test_held_queued_worker = nullptr;
    bool _test_fail_next_queued_begin                     = false;
    bool _test_fail_next_queued_rx_commit                 = false;
    bool _test_stall_task_stop                            = false;
#if LHAL_ESPIDF_I2C_SLAVE_LL_BE
    bool _test_run_worker_during_queued_end = false;
#endif
#endif
};

}  // namespace lhal::v2::i2c

#endif

#endif
