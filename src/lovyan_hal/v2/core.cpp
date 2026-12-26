// SPDX-License-Identifier: MIT

#include "../../LovyanHAL_v2.hpp"

#include <limits>
#include "../../../impl/lhal/v2/hal/console.inl"
#include "../../../impl/lhal/v2/hal/log.inl"
#include "../../../impl/lhal/v2/hal/diag.inl"
#include "../../../impl/lhal/v2/hal/data/stream.inl"
#include "../../../impl/lhal/v2/hal/bus/bus.inl"
#include "../../../impl/lhal/v2/hal/bus/end_result.inl"
#include "../../../impl/lhal/v2/hal/bus/transfer_result.inl"
#include "../../../impl/lhal/v2/hal/bus/allocation_core.inl"
#include "../../../impl/lhal/v2/hal/bus/local_backend.inl"
#include "../../../impl/lhal/v2/hal/service/service.inl"
#include "../../../impl/lhal/v2/hal/gpio/group.inl"
#include "../../../impl/lhal/v2/hal/memory/pool.inl"
#include "../../../impl/lhal/v2/hal/memory/allocator.inl"

#include <algorithm>
#include <cassert>
#include <cstring>

#if defined(ESP_PLATFORM)
#include <esp_heap_caps.h>
#endif

#if defined(ESP_PLATFORM)
namespace {
uint32_t lhalEspidfHeapCaps(lhal::v2::memory::usage_t usage)
{
    using lhal::v2::memory::usage_t;
    switch (usage) {
        case usage_t::PersistentSlow:
            return MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;

        case usage_t::Persistent:
        default:
            return MALLOC_CAP_DEFAULT;
    }
}

void* lhalEspidfMalloc(size_t size, lhal::v2::memory::usage_t usage)
{
    if (usage == lhal::v2::memory::usage_t::Temp || usage == lhal::v2::memory::usage_t::PersistentDma) {
        return lhal::v2::memory::detail::allocateEspidfTemp(size);
    }
    void* ptr = heap_caps_malloc(size, lhalEspidfHeapCaps(usage));
    if (ptr == nullptr && usage == lhal::v2::memory::usage_t::PersistentSlow) {
        ptr = heap_caps_malloc(size, MALLOC_CAP_DEFAULT);
    }
    return ptr;
}

void* lhalEspidfRealloc(void* ptr, size_t preserve_size, size_t new_size, lhal::v2::memory::usage_t usage)
{
    if (usage == lhal::v2::memory::usage_t::Temp || usage == lhal::v2::memory::usage_t::PersistentDma) {
        // Keep the old allocation live if an aligned DMA buffer cannot be obtained.
        void* next = lhalEspidfMalloc(new_size, usage);
        if (next != nullptr) {
            std::memcpy(next, ptr, std::min(preserve_size, new_size));
            heap_caps_free(ptr);
        }
        return next;
    }
    void* next = heap_caps_realloc(ptr, new_size, lhalEspidfHeapCaps(usage));
    if (next == nullptr && usage == lhal::v2::memory::usage_t::PersistentSlow) {
        next = heap_caps_realloc(ptr, new_size, MALLOC_CAP_DEFAULT);
    }
    return next;
}

void lhalEspidfFree(void* ptr)
{
    heap_caps_free(ptr);
}
}  // namespace
#endif

namespace lhal {
namespace v2 {
namespace memory {
Allocator& defaultAllocator()
{
    return getDefaultHal().Memory;
}
}  // namespace memory

namespace bus {
const LocalResourceContext& defaultLocalResources(void)
{
    static const LocalResourceContext resources = getDefaultHal().resourceDomain().localResources();
    return resources;
}

}  // namespace bus

namespace detail {
// Kind adapters/providers are NOT members here: each kind installs its
// axes independently on first use through the pull-registration hooks
// (`BusTraits::registerLocalPortable` / `registerLocalLogical` /
// `registerLocalSlave` below, reached via `IHalBackend::ensureKindRegistered`
// from that kind's BusView). A consumer that never touches a kind or axis
// therefore never links that backend graph, and never pays its construction
// cost either.
struct LocalConnectionState {
    bus::LocalBackend backend;

    explicit LocalConnectionState(const ResourceDomain& domain) : backend{domain}
    {
    }

    void bindLifetime(const std::shared_ptr<LocalConnectionState>& self)
    {
        backend.bindLifetime(self);
    }
};
}  // namespace detail

// ---- Hal dtor + begin / end (local & type-erased external binding) ----

Hal::~Hal()
{
    // Destruction cannot report anything and does not wait: buses the
    // registry still holds stay there (they co-own the domain state) and
    // are not closed here.
    setBackendAll(nullptr);
    auto& state = *_domain._state;
    if (_external_binding != nullptr) {
        if (_external_service_added && _external_binding->service() != nullptr) {
            (void)Services.remove(*_external_binding->service());
            _external_service_added = false;
        }
        if (_external_gpio_attached) {
            // The device's ports die with the binding: nothing in the
            // group may refer to them afterwards.
            Gpio.clearWatchers();
            (void)Gpio.detachDevice();
            _external_gpio_attached = false;
        }
        _external_binding.reset();
        runtime::MutexGuard guard{state.binding_mutex};
        state.binding = DomainBinding::Unbound;
        Gpio.holdExpanders(false);
    } else if (_local_connection) {
        runtime::MutexGuard guard{state.binding_mutex};
        if (state.local_binders != 0) {
            --state.local_binders;
        }
        if (_ending) {
            // Nobody is left to finish this end(). The device's GPIO is
            // still in slot 0 and the unclosed buses are still in the
            // registry, which is a local binding with quarantined buses:
            // a Hal that shares the domain can join it and end it.
            state.binding = DomainBinding::Local;
            Gpio.holdExpanders(false);
        }
    }
    _local_connection.reset();
    // Avoid recursive destruction through IRetiredStorage::next after a
    // long-running process has reconnected many times.
    while (_retired_storage != nullptr) {
        auto next        = std::move(_retired_storage->next);
        _retired_storage = std::move(next);
    }
}

// ---- Binding: begin / end ----

result_t<void> Hal::begin(void)
{
    return beginInternal(true);
}

result_t<void> Hal::beginLocalOnce(void)
{
    return beginInternal(false);
}

result_t<void> Hal::beginInternal(bool idempotent)
{
    auto& state = *_domain._state;
    {
        runtime::MutexGuard guard{state.binding_mutex};
        if (state.transition != detail::DomainTransition::None || state.binding == DomainBinding::Ending) {
            return lhal::v2::make_unexpected(error::error_t::BUSY);
        }
        if (_backend != nullptr) {
            if (!idempotent || _external_binding != nullptr) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
            }
            return {};
        }
        if (state.binding == DomainBinding::Remote) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }
        if (state.local_binders == std::numeric_limits<uint16_t>::max()) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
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
                state.binding = DomainBinding::Local;
                ++state.local_binders;
                hal._binding_generation.fetch_add(1, std::memory_order_acq_rel);
            }
            state.transition = detail::DomainTransition::None;
        }
    } settle{state, *this, false};

    auto bound   = bindLocal();
    settle.bound = bound.has_value();
    return bound;
}

result_t<void> Hal::bindLocal(void)
{
    auto& state = *_domain._state;
    std::shared_ptr<detail::LocalConnectionState> shared;
    {
        runtime::MutexGuard guard{state.binding_mutex};
        shared = std::static_pointer_cast<detail::LocalConnectionState>(state.local_connection.lock());
        if (!shared) {
            shared =
                std::shared_ptr<detail::LocalConnectionState>{new (std::nothrow) detail::LocalConnectionState(_domain)};
            if (shared) {
                shared->bindLifetime(shared);
                state.local_connection = shared;
            }
        }
    }
    if (!shared) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    if (!Gpio.hasGPIO(0)) {
        auto attached = Gpio.attachDevice(gpio::getGPIO());
        if (!attached.has_value()) {
            return lhal::v2::make_unexpected(attached.error());
        }
    }
    _local_connection = std::move(shared);
    setBackendAll(&_local_connection->backend);
    return {};
}

uint8_t Hal::boundDomainId(void) const
{
    if (_external_binding != nullptr) {
        return _external_binding->halBackend().ownerDomainId();
    }
    return _domain.ownerDomainId();
}

result_t<void> Hal::endBinding(uint64_t expected_generation)
{
    return endInternal(true, expected_generation);
}

result_t<void> Hal::end(void)
{
    return endInternal(false, 0);
}

result_t<void> Hal::endInternal(bool check_generation, uint64_t expected_generation)
{
    if (Gpio.dispatchingOnThisTask()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto& state = *_domain._state;
    {
        runtime::MutexGuard guard{state.binding_mutex};
        // First, as in begin(): nothing of this Hal is read while a
        // transition (its own, from another task, included) is running.
        if (state.transition != detail::DomainTransition::None) {
            return lhal::v2::make_unexpected(error::error_t::BUSY);
        }
        if (check_generation && _binding_generation.load(std::memory_order_acquire) != expected_generation) {
            return {};
        }
        if (!_ending) {
            if (_external_binding == nullptr && !_local_connection) {
                // Not bound (or bound through the test seam): nothing to end.
                return {};
            }
            if (_external_binding == nullptr && state.local_binders > 1) {
                // Others still use the local binding: only this Hal leaves.
                --state.local_binders;
                setBackendAll(nullptr);
                _local_connection.reset();
                return {};
            }
        }
        state.transition = detail::DomainTransition::Ending;
    }

    // Publishes what this attempt reached and gives the transition back
    // on every way out. An exception leaves through here too: thrown
    // after the buses started to close, the registry has quarantined
    // what was not closed, which is the Ending state and can be retried.
    struct Settle {
        Hal& hal;
        detail::DomainState& state;
        EndProgress progress;
        bool closing;
        bool returned;
        ~Settle()
        {
            if (!returned && closing && progress == EndProgress::Unchanged) {
                progress = EndProgress::Partial;
            }
            runtime::MutexGuard guard{state.binding_mutex};
            if (progress == EndProgress::Done) {
                state.binding       = DomainBinding::Unbound;
                state.local_binders = 0;
                hal._ending         = false;
            } else if (progress == EndProgress::Partial) {
                state.binding = DomainBinding::Ending;
                hal._ending   = true;
            }
            // No expander may join a domain whose end() is unfinished;
            // an attempt that changed nothing leaves this as it found it.
            hal.Gpio.holdExpanders(hal._ending);
            state.transition = detail::DomainTransition::None;
        }
    } settle{*this, state, EndProgress::Unchanged, false, false};

    // From here until this attempt is settled an expander cannot be
    // added, so the check in disconnect() cannot be overtaken.
    Gpio.holdExpanders(true);
    auto ended      = disconnect(settle.progress, settle.closing);
    settle.returned = true;
    return ended;
}

result_t<void> Hal::disconnect(EndProgress& progress, bool& closing)
{
    auto& registry       = bus::GlobalBusRegistry::instance();
    const uint8_t domain = boundDomainId();

    // Checked on every attempt, a retry of an unfinished end() included:
    // unbinding would leave the expander behind in an unbound domain.
    if (Gpio.hasExpander()) {
        LHAL_LOGW("hal", "end: a GPIO expander is still registered (remove slots 1 and above first)");
        return lhal::v2::make_unexpected(error::error_t::BUSY);
    }
    if (!_ending) {
        // Checked before anything changes: what the application still
        // holds is not taken away from it.
        const auto usage = registry.domainUsage(domain);
        if (domain != 0 && usage.busy()) {
            LHAL_LOGW("hal", "end: buses in use: %u in an Access, %u being opened or closed, %u with remote IDs",
                      static_cast<unsigned>(usage.in_access), static_cast<unsigned>(usage.in_transition),
                      static_cast<unsigned>(usage.wire_referenced));
            return lhal::v2::make_unexpected(error::error_t::BUSY);
        }
    }

    // No new bus from here on; the registry refuses the rest while it closes.
    auto* const backend = _backend;
    setBackendAll(nullptr);
    closing = true;

    if (domain != 0) {
        // Whether this attempt changed anything is taken from what the
        // close reports about itself, not from counting the domain's
        // buses before and after: another task may close one meanwhile.
        auto closed  = registry.closeDomainDetailed(domain);
        bool changed = closed.mutated;
        if (!closed.ok() && closed.peer_unconfirmed && _external_binding != nullptr) {
            LHAL_LOGW("hal", "end: the peer did not confirm a bus release (%s); dropping the session",
                      error::toString(closed.error));
            if (_external_binding->onPeerUnconfirmedClose()) {
                // The binding cannot go back to what it was.
                changed = true;
                closed  = registry.closeDomainDetailed(domain);
            }
        }
        if (!closed.ok()) {
            if (!_ending && !changed) {
                // Nothing was closed (an Access began after the check, or
                // every teardown reported no change): still bound as before.
                setBackendAll(backend);
                closing = false;
                LHAL_LOGW("hal", "end: no bus could be closed (%s)", error::toString(closed.error));
                return lhal::v2::make_unexpected(closed.error);
            }
            const auto left = registry.domainUsage(domain);
            LHAL_LOGW("hal", "end: %u bus(es) could not be closed (%s); call end() again to retry",
                      static_cast<unsigned>(left.live + left.quarantined), error::toString(closed.error));
            progress = EndProgress::Partial;
            return lhal::v2::make_unexpected(closed.error);
        }
    }

    auto released = releaseBinding();
    if (!released.has_value()) {
        progress = EndProgress::Partial;
        return released;
    }
    progress = EndProgress::Done;
    return {};
}

// Every bus is closed: take the device out of the domain.
result_t<void> Hal::releaseBinding(void)
{
    if (_external_service_added && _external_binding != nullptr && _external_binding->service() != nullptr) {
        auto removed = Services.remove(*_external_binding->service());
        if (!removed.has_value()) {
            return lhal::v2::make_unexpected(removed.error());
        }
        _external_service_added = false;
    }
    // The sink goes first, and waits for a callback in flight: after
    // this nothing reads the ports that leave below.
    auto unwatched = Gpio.setWatchSink(nullptr, nullptr);
    if (!unwatched.has_value()) {
        return lhal::v2::make_unexpected(unwatched.error());
    }
    if (_external_binding != nullptr) {
        if (_external_gpio_attached) {
            auto detached = Gpio.detachDevice();
            if (!detached.has_value()) {
                return lhal::v2::make_unexpected(detached.error());
            }
            _external_gpio_attached = false;
        }
        (void)_external_binding->closeSession();
        // Pins handed out earlier keep their port storage until this Hal dies.
        retainRetiredStorage(_external_binding.get());
        _external_binding.reset();
    } else {
        if (Gpio.hasGPIO(0)) {
            auto detached = Gpio.detachDevice();
            if (!detached.has_value()) {
                return lhal::v2::make_unexpected(detached.error());
            }
        }
        _local_connection.reset();
    }
    return {};
}

// The default Hal is only constructed here. It is bound by the
// application's DefaultHal.begin(), like every other Hal.
HalCore::HalCore()
#if defined(ESP_PLATFORM)
    : _hal{ResourceDomain{memory::FallbackOps{&lhalEspidfMalloc, &lhalEspidfRealloc, &lhalEspidfFree}}}
#endif
{
}

Hal& DefaultHal = getDefaultHal();
Hal& Lovyan_Hal = getDefaultHal();
}  // namespace v2
}  // namespace lhal

// Shared strong provider anchor in the mandatory entry-point TU.
// Linking a second HAL provider's mandatory entry-point TU in the same binary
// fails at link time with a multiple-definition error.
extern "C" const uint32_t lhal_if_v2_provider_anchor = 0x4C48414Cu;  // "LHAL"

extern "C" lhal_if_v2_status_t lhal_if_v2_begin(void)
{
    auto r = lhal::v2::DefaultHal.begin();
    return r.has_value() ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_OK)
                         : static_cast<lhal_if_v2_status_t>(r.error());
}

extern "C" lhal_if_v2_status_t lhal_if_v2_end(void)
{
    auto r = lhal::v2::DefaultHal.end();
    return r.has_value() ? static_cast<lhal_if_v2_status_t>(LHAL_IF_V2_OK)
                         : static_cast<lhal_if_v2_status_t>(r.error());
}
