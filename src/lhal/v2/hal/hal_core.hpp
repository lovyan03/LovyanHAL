// SPDX-License-Identifier: MIT
#ifndef LHAL_HAL_V2_HAL_CORE_HPP_
#define LHAL_HAL_V2_HAL_CORE_HPP_

// Hal — the public HAL facade type.
//
// `Hal` exposes ResourceDomain-owned GPIOGroup, ServiceRunner, memory
// Allocator, and registry-backed per-kind BusViews behind a backend pointer. Callers
// write `void scan(Hal& hal) { hal.I2C.acquire(...); }` and the
// same function works for both local and remote backends.
//
// A Hal is not bound to anything when it is constructed. `begin()` decides
// once what it talks to; buses and the pins of that device exist from then
// until `end()`:
//   - Local: `DefaultHal.begin()` (or `Hal hal; hal.begin()` for an isolated
//     domain, `Hal hal{domain}` to share one).
//   - Remote: `Hal remote; remote::connect(remote, "uart:/dev/ttyUSB0")`
//     (declared in remote/remote_connection.hpp). connect establishes the
//     transport and creates a RemoteBackend; afterwards
//     `remote.I2C.acquire()` creates proxy buses on the remote peer and
//     `remote.Gpio.tryGetPin(5)` is pin 5 of that peer.
//
// HalCore — internal singleton that owns the default Hal facade.
//
// The Hal is exposed through `getDefaultHal()`
// and `DefaultHal`.
//
// Instance access:
//   - `getDefaultHal()` (Magic Static; first-use lazy; thread-safe by
//     C++17 §6.7).
//   - `extern Hal& DefaultHal` — eager-initialized alias used by the
//     public `DefaultHal.Gpio.foo()` syntax. Defined in LHAL_v2.cpp.
//
// Important caveat:
//   - `DefaultHal` is a public syntax sugar with eager initialization.
//     Use it only from caller-side code (setup / loop / function-local
//     scopes). From namespace-scope initializers or another library's
//     global constructor, ALWAYS go through `getDefaultHal()` to avoid the
//     static initialization order fiasco. Either way the object is only
//     constructed there, not bound: nothing can be acquired before
//     `begin()`, so keep pins as `gpio_number_t` in constructors.
//
// Placement: an exception to the 1:1 namespace/filename rule. The
// file stem is `hal_core`, the namespace is `lhal::v2`, the class
// is `Hal` / `HalCore`. See spec/architecture.md, the namespace-rule
// exception clause.

#include "../../lhal_config.hpp"  // LHAL_INLINE_V2

#include <atomic>
#include <cstdint>

#include "bus/hal_backend.hpp"
#include "bus/hal_binding.hpp"
#include "bus/local_backend.hpp"
#include "gpio/group.hpp"
#include "i2c/i2c.hpp"
#include "i2s/i2s.hpp"
#include "memory/allocator.hpp"
#include "pdm/pdm.hpp"
#include "resource_domain.hpp"
#include "service/service.hpp"
#include "spi/spi.hpp"
#include "uart/uart.hpp"

namespace lhal {
namespace v2 {
class HalCore;

namespace detail {
struct LocalConnectionState;
}

/*!
  @brief Public HAL facade — local and remote share this surface.

  A `Hal` exposes the resource objects co-owned by its `ResourceDomain`
  (GPIO, service runner, memory allocator, registry) and per-kind bus views
  behind an `IHalBackend*`. `begin()` binds it to this MCU or to a remote
  device; `HalCore` only constructs the default `DefaultHal`.
  User code writes `void scan(Hal& hal)` and works with either:
  @code
  void scanI2C(Hal& hal) {
      i2c::BusConfig cfg = i2c::BusConfig{}.setPinScl(22).setPinSda(21);
      auto bus = hal.I2C.acquire(cfg);
      // works identically for local and remote
  }
  DefaultHal.begin();
  scanI2C(DefaultHal);      // local
  Hal remote;
  auto connected = remote::connect(remote, "uart:/dev/ttyUSB0");  // remote/remote_connection.hpp
  scanI2C(remote);      // the device on the other end
  @endcode

  Copy and move are disabled: the local singleton must not move, and
  remote instances hold non-trivial state (connections, proxy caches).
  Use `Hal&` for passing and `std::unique_ptr<Hal>` for ownership
  (e.g. `std::vector<std::unique_ptr<Hal>>`).
 */
class Hal {
#if defined(LHAL_TEST_REMOTE_ADOPTION_FAULTS)
public:
    enum class RemoteAdoptionStep : uint8_t {
        AddGpio,
        AddService,
    };

private:
    struct RemoteAdoptionFault {
        RemoteAdoptionStep step = RemoteAdoptionStep::AddGpio;
        error::error_t error    = error::error_t::OK;
    };
    RemoteAdoptionFault _remote_adoption_fault{};
    bool _remote_adoption_fault_armed = false;
#endif
    ResourceDomain _domain;
    bus::IHalBackend* _backend;
    std::shared_ptr<detail::LocalConnectionState> _local_connection;
    std::unique_ptr<bus::IHalBinding> _external_binding;
    // A Pin/PortAccess is a non-owning value handle. Preserve only the
    // disconnected GPIO ports until this Hal dies; never retain the old
    // connection, session object, or transport buffers.
    std::unique_ptr<bus::IRetiredStorage> _retired_storage;
    std::atomic<uint64_t> _binding_generation{0};
    // The external device's GPIO is registered as slot 0 of `Gpio`, and its
    // service in `Services`.
    bool _external_gpio_attached = false;
    bool _external_service_added = false;
    // end() left the domain in DomainBinding::Ending and this Hal is the
    // one that finishes it.
    bool _ending = false;

public:
    gpio::GPIOGroup& Gpio;
    service::ServiceRunner& Services;
    memory::Allocator& Memory;

    /*!
      @name Per-kind bus access.

      All kinds are backend-delegating views:
      `hal.I2C.acquire(cfg)` / `hal.SPI.acquire(cfg)` /
      `hal.UART.acquire(cfg)` / `hal.I2S.acquire(cfg)` / `hal.PDM.acquire(cfg)` intern the bus
      for `cfg`'s pins and return a handle to it — one physical wiring,
      one bus. The process-wide bus registry owns the bus; it stays open
      until `close(handle)` on the same view (or on another `Hal` sharing
      this one's `ResourceDomain`), or until `end()`. Before `begin()`
      every `acquire` returns `NOT_CONNECTED`.
      @{
     */
    i2c::BusView I2C;
    spi::BusView SPI;
    uart::BusView UART;
    i2s::BusView I2S;
    pdm::BusView PDM;
    /*! @} */

    Hal() : _domain{}, _backend{nullptr}, Gpio{_domain.gpio()}, Services{_domain.services()}, Memory{_domain.memory()}
    {
    }

    explicit Hal(const ResourceDomain& domain)
        : _domain{domain},
          _backend{nullptr},
          Gpio{_domain.gpio()},
          Services{_domain.services()},
          Memory{_domain.memory()}
    {
    }

    ~Hal();

    bus::IHalBackend* backend(void)
    {
        return _backend;
    }

    const ResourceDomain& resourceDomain(void) const
    {
        return _domain;
    }

    /*!
      @name Binding (decided once, released by end).

      A `Hal` is the window to exactly one device. `begin()` binds it
      to the MCU (or host) this code runs on; `remote::connect(hal,
      endpoint)` (remote/remote_connection.hpp) names
      the device: `nullptr`, `""` or `"local"` for this one,
      `"uart:<path>"` for a serial link (e.g. "uart:/dev/ttyUSB0",
      "uart:COM5") and `"tcp:<host>:<port>"` for TCP
      (e.g. "tcp:192.168.1.10:3333"). The defaulted `DeviceConfig` is
      sufficient for a standard connection. Binding fills slot 0 of
      `Gpio` with the pins of that device, so `Gpio.tryGetPin(5)` is
      pin 5 of whatever this `Hal` talks to.

      The binding is never replaced: to talk to another device use
      another `Hal`, or `end()` this one first. To use host-local buses
      and a remote device at the same time, construct a second `Hal`
      for the remote side.

      The binding is a property of the `ResourceDomain`. A `Hal` that
      shares a locally bound domain joins it with `begin()`; a domain
      bound to a remote device accepts no second `Hal`
      (`INVALID_STATE`).
      @{
     */

    /*!
      @brief Bind to the local device. The only idempotent form.

      `OK` when this `Hal` is already bound locally. `INVALID_STATE`
      when it, or its domain, is bound to a remote device. `BUSY` while
      an `end()` of the domain has not finished, and while another
      `begin()` or `end()` of the domain is running (on this `Hal` from
      another task, or on a `Hal` that shares the domain).
      `OUT_OF_RESOURCE` when the domain cannot take another `Hal`.
     */
    [[nodiscard]] result_t<void> begin(void);

    /*!
      @brief Bind to the local device, rejecting if already bound (`INVALID_STATE`).

      Non-idempotent counterpart of `begin()` used when an explicit device
      binding is requested (e.g. `remote::connect(hal, "local")`).
     */
    [[nodiscard]] result_t<void> beginLocalOnce(void);

    /*!
      @brief Bind to an exclusive external backend constructed by `make_binding`.

      Reserves the domain transition, validates that this `Hal` and its
      domain are unbound, invokes `make_binding()` (expected to return
      `result_t<std::unique_ptr<bus::IHalBinding>>`), attaches slot-0 GPIO
      and service if present, and transfers ownership of the binding into
      this `Hal`. Rolls back partially attached resources on failure.
     */
    template <typename Factory>
    [[nodiscard]] result_t<void> bindExternal(Factory&& make_binding)
    {
        auto& state = *_domain._state;
        {
            runtime::MutexGuard guard{state.binding_mutex};
            if (state.transition != detail::DomainTransition::None || state.binding == DomainBinding::Ending) {
                return lhal::v2::make_unexpected(error::error_t::BUSY);
            }
            if (_backend != nullptr || state.binding != DomainBinding::Unbound) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
            }
            state.transition = detail::DomainTransition::Beginning;
        }

        struct Settle {
            detail::DomainState& state;
            Hal& hal;
            bool bound;
            ~Settle()
            {
                runtime::MutexGuard guard{state.binding_mutex};
                if (bound) {
                    state.binding = DomainBinding::Remote;
                    hal._binding_generation.fetch_add(1, std::memory_order_acq_rel);
                }
                state.transition = detail::DomainTransition::None;
            }
        } settle{state, *this, false};

        auto created = make_binding();
        if (!created.has_value()) {
            return lhal::v2::make_unexpected(created.error());
        }
        auto adopted = adoptExternalBinding(std::move(created.value()));
        settle.bound = adopted.has_value();
        return adopted;
    }

    /*!
      @brief Close every bus of the binding and unbind.

      `OK` when this `Hal` is not bound. Otherwise, checked before
      anything changes (`BUSY`, with the obstacle logged): a GPIO
      expander the application registered (slot 1 and above) is still
      there, or a bus of the binding has an Access in progress or
      waiting, is being constructed or closed, or still has remote wire
      IDs. Idle buses do not block: they are closed here, and an
      Accessor still bound to one reports `CLOSED` from then on. `BUSY`
      also while another `begin()` or `end()` of the domain is running.
      While `end()` runs, `Gpio.addGPIO()` returns `BUSY`.

      When some bus could be closed and another could not, the first
      error is returned and the domain stays in `DomainBinding::Ending`:
      every handle from before is closed (also that of a bus whose
      teardown changed nothing), `begin()` and `Gpio.addGPIO()` return
      `BUSY`, and calling `end()` again retries the rest. When no bus
      could be closed, nothing has changed and the binding stays as it
      was. A remote peer that does not confirm the release of a bus (the
      request cannot be delivered, or it does not answer) does not hold
      `end()` back: the connection is going away, so the session is
      closed and the proxies are closed locally. A failure that is not
      the peer's is not treated that way.

      If a teardown throws, the exception passes through `end()`; the
      domain is then in `Ending` as after any other partial close.

      On success the watch sink and all watches are removed, slot 0 of
      `Gpio` is emptied, a remote connection is closed, and the `Hal`
      can `begin()` again, with another device if wanted. Pins are
      plain values that cannot be tracked: drop them before `end()`. A
      remote pin kept across it reads its last level and ignores
      writes; a local pin still refers to the MCU.

      A `Hal` that shares a locally bound domain with others only
      leaves it; the last one to leave closes the buses.
     */
    [[nodiscard]] result_t<void> end(void);

    /*!
      @brief End the current binding only if its generation matches `expected_generation`.

      Returns `OK` without touching a newer binding when the generation no
      longer matches.
     */
    [[nodiscard]] result_t<void> endBinding(uint64_t expected_generation);
    /*! @} */

    /*! @brief Whether this Hal currently owns an external binding (e.g. remote). */
    bool hasExternalBinding(void) const
    {
        return _external_binding != nullptr;
    }

    /*! @brief Borrowed pointer to the current external binding, or nullptr. */
    bus::IHalBinding* externalBinding(void)
    {
        return _external_binding.get();
    }
    const bus::IHalBinding* externalBinding(void) const
    {
        return _external_binding.get();
    }

    /*! @brief Monotonically incremented on each successful bind. */
    uint64_t bindingGeneration(void) const
    {
        return _binding_generation.load(std::memory_order_acquire);
    }

#if defined(LHAL_TEST_REMOTE_ADOPTION_FAULTS)
    // The next begin() to a remote device fails at `step` with `error`.
    void setRemoteAdoptionFault(RemoteAdoptionStep step, error::error_t error)
    {
        _remote_adoption_fault       = {step, error};
        _remote_adoption_fault_armed = true;
    }
#endif

    Hal(const Hal&)            = delete;
    Hal& operator=(const Hal&) = delete;
    Hal(Hal&&)                 = delete;
    Hal& operator=(Hal&&)      = delete;

protected:
    // Test seam: views bound to `backend` without a domain binding.
    // begin()/end() are not meant to be used on such an object.
    explicit Hal(bus::IHalBackend* backend)
        : _domain{},
          _backend{backend},
          Gpio{_domain.gpio()},
          Services{_domain.services()},
          Memory{_domain.memory()},
          I2C{backend},
          SPI{backend},
          UART{backend},
          I2S{backend},
          PDM{backend}
    {
    }

    friend class HalCore;

private:
    // What an attempt to end the binding left behind.
    enum class EndProgress : uint8_t {
        Unchanged,  // nothing was closed; the binding is as it was
        Partial,    // some buses are closed, some could not be
        Done,       // everything is closed and released
    };

    result_t<void> beginInternal(bool idempotent);
    result_t<void> endInternal(bool check_generation, uint64_t expected_generation);
    result_t<void> bindLocal(void);
    // The work behind end(), with the domain's transition held.
    // `closing` is set once the buses may have started to close.
    result_t<void> disconnect(EndProgress& progress, bool& closing);
    result_t<void> releaseBinding(void);
    uint8_t boundDomainId(void) const;

    template <typename Operation>
    result_t<void> runRemoteAdoptionStep(
#if defined(LHAL_TEST_REMOTE_ADOPTION_FAULTS)
        RemoteAdoptionStep step,
#endif
        Operation&& operation)
    {
#if defined(LHAL_TEST_REMOTE_ADOPTION_FAULTS)
        if (_remote_adoption_fault_armed && _remote_adoption_fault.step == step) {
            _remote_adoption_fault_armed = false;
            return lhal::v2::make_unexpected(_remote_adoption_fault.error);
        }
#endif
        return operation();
    }
    void setBackendAll(bus::IHalBackend* backend)
    {
        _backend = backend;
        I2C.setBackend(backend);
        SPI.setBackend(backend);
        UART.setBackend(backend);
        I2S.setBackend(backend);
        PDM.setBackend(backend);
    }
    // Keep the storage behind pins of an external binding that is going away.
    void retainRetiredStorage(bus::IHalBinding* binding)
    {
        if (binding == nullptr) {
            return;
        }
        auto storage = binding->releaseRetiredStorage();
        if (storage != nullptr) {
            storage->next    = std::move(_retired_storage);
            _retired_storage = std::move(storage);
        }
    }
    // Publish an established external binding as this Hal's binding. The
    // domain is unbound here (bindExternal checked it), so there is nothing
    // to replace: the device's GPIO becomes slot 0, its service joins the
    // runner, and a failure of either takes the other back out.
    result_t<void> adoptExternalBinding(std::unique_ptr<bus::IHalBinding> binding)
    {
        if (binding == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        struct RollbackGuard {
            Hal& hal;
            bus::IHalBinding& binding;
            bool committed = false;
            ~RollbackGuard()
            {
                if (committed) {
                    return;
                }
                if (hal._external_service_added && binding.service() != nullptr) {
                    (void)hal.Services.remove(*binding.service());
                    hal._external_service_added = false;
                }
                (void)binding.closeSession();
                if (hal._external_gpio_attached) {
                    (void)hal.Gpio.detachDevice();
                    hal._external_gpio_attached = false;
                }
            }
        } rollback{*this, *binding};

        const gpio::IGPIO* device_gpio = binding->gpio();
        if (device_gpio != nullptr) {
            auto attached = runRemoteAdoptionStep(
#if defined(LHAL_TEST_REMOTE_ADOPTION_FAULTS)
                RemoteAdoptionStep::AddGpio,
#endif
                [&]() { return Gpio.attachDevice(device_gpio); });
            if (!attached.has_value()) {
                return lhal::v2::make_unexpected(attached.error());
            }
            _external_gpio_attached = true;
            binding->bindGpioEvents(Gpio, 0);
        }
        if (binding->service() != nullptr) {
            auto added = runRemoteAdoptionStep(
#if defined(LHAL_TEST_REMOTE_ADOPTION_FAULTS)
                RemoteAdoptionStep::AddService,
#endif
                [&]() { return Services.add(*binding->service()); });
            if (!added.has_value()) {
                return lhal::v2::make_unexpected(added.error());
            }
            _external_service_added = true;
        }
        rollback.committed = true;
        _external_binding  = std::move(binding);
        setBackendAll(&_external_binding->halBackend());
        return {};
    }
};

/*!
  @brief Internal singleton bootstrapping the default Hal facade.

  The public surface lives in `Hal _hal`; callers interact through
  `getDefaultHal()` / `DefaultHal` which return `Hal&`.
 */
class HalCore {
public:
    Hal& hal(void)
    {
        return _hal;
    }

    HalCore(const HalCore&)            = delete;
    HalCore& operator=(const HalCore&) = delete;
    HalCore(HalCore&&)                 = delete;
    HalCore& operator=(HalCore&&)      = delete;

private:
    HalCore();
    Hal _hal;

    friend Hal& getDefaultHal();
};

// ----- instance accessor -----

/*!
  @brief Singleton accessor (Magic Static; first-use lazy;
         thread-safe by C++17 §6.7).

  Typical callers use `DefaultHal.*`, but namespace-scope
  initializers and another library's global ctor MUST call
  `getDefaultHal()` directly to avoid the static initialization
  order fiasco.
 */
inline Hal& getDefaultHal()
{
    static HalCore s_core;
    return s_core._hal;
}

/*!
  @brief Reference alias for the `DefaultHal.Gpio.foo()` syntax.

  Eager-initialized: namespace-scope dynamic initialization runs
  `getDefaultHal()` once at startup. The actual ctor body is still
  protected by the Magic Static guard. The definition lives in
  LHAL_v2.cpp.
 */
extern Hal& DefaultHal;
}  // namespace v2
}  // namespace lhal

#endif  // LHAL_HAL_V2_HAL_CORE_HPP_
