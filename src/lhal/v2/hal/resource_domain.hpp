// SPDX-License-Identifier: MIT

#ifndef LHAL_RESOURCE_DOMAIN_HPP_
#define LHAL_RESOURCE_DOMAIN_HPP_

#include "bus/global_registry.hpp"
#include "bus/native_binding.hpp"
#include "bus/resource_interner.hpp"
#include "gpio/group.hpp"
#include "memory/allocator.hpp"
#include "service/service.hpp"

#include <cstdint>
#include <memory>
#include <new>

namespace lhal::v2 {

namespace bus {
class LocalBackend;
}

/*!
  @brief What a `ResourceDomain` is bound to.

  The binding belongs to the domain, not to a `Hal`: `Hal::begin` sets it and
  `Hal::end` clears it, and every `Hal` that shares the domain sees the same
  one. Buses and the pins of the connected device exist only while the domain
  is bound.
 */
enum class DomainBinding : uint8_t {
    Unbound,  //!< Not bound: buses and device pins are unavailable.
    Local,    //!< Bound to the MCU (or host) this code runs on.
    Remote,   //!< Bound to a remote device.
    Ending,   //!< `Hal::end` started and could not close every bus yet; calling it again retries.
};

namespace detail {

/*! @brief A `Hal::begin` or `Hal::end` of a domain that is running outside its mutex. */
enum class DomainTransition : uint8_t {
    None,
    Beginning,  //!< A begin() is binding, or joining a local binding.
    Ending,     //!< An end() is closing the buses of the domain.
};

/*! @brief Co-owned storage behind a local ResourceDomain facade. */
struct DomainState {
    bus::FixedNativeInterner<bus::NativeIdentity, bus::GlobalBusRegistry::kCapacity> native_identities;
    // Owner domain id of this domain's buses in the global bus registry; 0
    // when every id was in use (acquisition then fails with OUT_OF_RESOURCE).
    uint8_t owner_domain_id = 0;
    gpio::GPIOGroup gpio;
    service::ServiceRunner services;
    memory::Allocator memory;
    std::shared_ptr<bus::IPathInterner> paths;
    std::weak_ptr<void> local_connection;
    // Guards everything below, `local_connection`, and the binding members
    // of every Hal on this domain (its backend, connection and ending flag).
    // While `transition` is not None the Hal that set it also writes its own
    // members outside the mutex, so a reader checks `transition` first.
    runtime::Mutex binding_mutex;
    DomainBinding binding = DomainBinding::Unbound;
    // Hal objects currently bound to this domain's local backend. The buses
    // of the domain are closed when the last of them calls end().
    uint16_t local_binders = 0;
    // A begin() or end() of this domain is running outside the mutex; another
    // one started meanwhile is told BUSY instead of waiting.
    DomainTransition transition = DomainTransition::None;

    explicit DomainState(memory::FallbackOps fallback = {}, std::shared_ptr<bus::IPathInterner> path_interner = {})
        : memory{fallback}, paths{std::move(path_interner)}
    {
        auto id = bus::GlobalBusRegistry::instance().allocateDomainId();
        if (id.has_value()) {
            owner_domain_id = id.value();
        }
        gpio.bindServiceRunner(&services);
    }

    ~DomainState()
    {
        // GPIOGroup and its poll service belong to the domain, not to any
        // individual Hal facade. Stop callbacks before member destruction.
        gpio.clearWatchers();
        // Every registry bus of this domain co-owns this state through its
        // resource lifetime, so this runs while (or after) the last one is
        // destroyed. The registry completes the release once the last slot is free.
        bus::GlobalBusRegistry::instance().releaseDomainId(owner_domain_id);
    }

    DomainState(const DomainState&)            = delete;
    DomainState& operator=(const DomainState&) = delete;
};

// LocalResourceContext::binding_check of a domain's resources: a local bus
// takes its pins from the domain's GPIO group, which holds the pins of the
// local device only while the domain is bound to it and no end() is closing
// the buses. A Hal joining a local binding does not interrupt that.
inline result_t<void> domainAcceptsLocalBus(void* owner)
{
    auto* const state = static_cast<DomainState*>(owner);
    runtime::MutexGuard guard{state->binding_mutex};
    if (state->binding == DomainBinding::Remote) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    if (state->binding != DomainBinding::Local || state->transition == DomainTransition::Ending) {
        return lhal::v2::make_unexpected(error::error_t::NOT_CONNECTED);
    }
    return {};
}

struct DomainStateDeleter {
    void operator()(DomainState* state) const
    {
        if (state == nullptr) {
            return;
        }
        state->~DomainState();
        void* raw = *(reinterpret_cast<void**>(state) - 1);
        ::operator delete(raw);
    }
};

inline std::shared_ptr<DomainState> makeDomainState(memory::FallbackOps fallback              = {},
                                                    std::shared_ptr<bus::IPathInterner> paths = {})
{
    constexpr size_t alignment = alignof(DomainState);
    static_assert((alignment & (alignment - 1u)) == 0u, "DomainState alignment must be a power of two");

    // Some embedded libstdc++ ports declare aligned new but cannot link it
    // (ESP8266 lacks memalign). Over-allocate through ordinary new, retain the
    // original pointer immediately before the aligned object, and let the
    // shared owner use the matching ordinary delete.
    void* raw                              = ::operator new(sizeof(DomainState) + alignment - 1u + sizeof(void*));
    const uintptr_t low                    = reinterpret_cast<uintptr_t>(raw) + sizeof(void*);
    const uintptr_t at                     = (low + alignment - 1u) & ~(static_cast<uintptr_t>(alignment) - 1u);
    auto* state                            = reinterpret_cast<DomainState*>(at);
    *(reinterpret_cast<void**>(state) - 1) = raw;
    new (state) DomainState{fallback, std::move(paths)};
    return std::shared_ptr<DomainState>{state, DomainStateDeleter{}};
}

}  // namespace detail

/*! @brief Local resource namespace and injectable backend dependencies.

  A facade is cheap to copy and co-owns its state. Buses created in this
  domain retain the same state, so GPIO/service/memory dependencies outlive a
  stack-local facade. Each domain reserves its own owner domain id in the
  process-wide bus registry: two independently constructed domains may use
  identical ResourceKey values without interning the same Bus. The registry
  owns the buses; they stay open until closed, even after every facade of the
  domain is gone.
 */
class ResourceDomain {
public:
    ResourceDomain() : _state{detail::makeDomainState()}
    {
    }
    explicit ResourceDomain(memory::FallbackOps fallback) : _state{detail::makeDomainState(fallback)}
    {
    }
    explicit ResourceDomain(std::shared_ptr<bus::IPathInterner> paths)
        : _state{detail::makeDomainState({}, std::move(paths))}
    {
    }
    ResourceDomain(memory::FallbackOps fallback, std::shared_ptr<bus::IPathInterner> paths)
        : _state{detail::makeDomainState(fallback, std::move(paths))}
    {
    }

    gpio::GPIOGroup& gpio(void) const
    {
        return _state->gpio;
    }
    service::ServiceRunner& services(void) const
    {
        return _state->services;
    }
    memory::Allocator& memory(void) const
    {
        return _state->memory;
    }
    /*! @brief Owner domain id of this domain in the global bus registry (0 when none could be reserved). */
    uint8_t ownerDomainId(void) const
    {
        return _state->owner_domain_id;
    }
    /*! @brief What this domain is bound to right now (a snapshot). */
    DomainBinding binding(void) const
    {
        runtime::MutexGuard guard{_state->binding_mutex};
        return _state->binding;
    }
    bus::FixedNativeInterner<bus::NativeIdentity, bus::GlobalBusRegistry::kCapacity>& nativeInterner(void) const
    {
        return _state->native_identities;
    }
    /*!
      @brief Take a claim on a native resource of this domain.

      The same resource always yields the same token while any claim on it
      is held, which is how the bus registry recognizes one native resource
      behind two requests (see `bus::NativeClaim`).
     */
    result_t<bus::NativeClaim> claimNative(const bus::NativeIdentity& identity) const
    {
        return bus::NativeClaim::make(_state->native_identities, _state, identity);
    }

    /*!
      @brief The resources a local bus of this domain is built on.

      They carry the domain's binding check: a bus that resolves pins through
      them can be opened only while the domain is bound to the local device
      (see `bus::LocalResourceContext::usable`).
     */
    bus::LocalResourceContext localResources(void) const
    {
        return {&_state->gpio,
                &_state->services,
                &_state->memory,
                _state,
                &detail::domainAcceptsLocalBus,
                static_cast<void*>(_state.get())};
    }
    bus::IPathInterner* pathInterner(void) const
    {
        return _state->paths.get();
    }

    bool sharesStateWith(const ResourceDomain& other) const
    {
        return _state == other._state;
    }

private:
    std::shared_ptr<detail::DomainState> _state;

    friend class Hal;
    friend class bus::LocalBackend;
};

}  // namespace lhal::v2

#endif  // LHAL_RESOURCE_DOMAIN_HPP_
