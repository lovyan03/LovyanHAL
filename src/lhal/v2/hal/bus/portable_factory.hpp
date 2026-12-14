// SPDX-License-Identifier: MIT

#ifndef LHAL_BUS_PORTABLE_FACTORY_HPP_
#define LHAL_BUS_PORTABLE_FACTORY_HPP_

#include "bus.hpp"
#include "native_binding.hpp"

#include <memory>
#include <new>
#include <type_traits>
#include <utility>

namespace lhal::v2::bus {

namespace detail {
template <class Backend, class KindConfig, class = void>
struct HasPortableNativeIdentity : std::false_type {};
template <class Backend, class KindConfig>
struct HasPortableNativeIdentity<Backend, KindConfig,
                                 decltype(void(Backend::portableNativeIdentity(std::declval<const KindConfig&>())))>
    : std::true_type {};

template <class Backend, class KindConfig>
NativeIdentity portableNativeIdentity(const KindConfig& config, std::true_type)
{
    return Backend::portableNativeIdentity(config);
}
template <class Backend, class KindConfig>
NativeIdentity portableNativeIdentity(const KindConfig&, std::false_type)
{
    return {};
}
}  // namespace detail

/*!
  @brief The native resource `Backend::init(config)` uses without being told.

  A backend whose portable init always lands on one framework object or
  controller (the default `Wire`, UART0) declares
  `static NativeIdentity portableNativeIdentity(const KindConfig&)` with the
  same identity its native policy would intern for that resource. The
  registry then sees the portable bus and a native-policy bus of the same
  resource as one. A backend without the function, or an invalid identity,
  means the portable bus uses nothing a native policy could also name.
 */
template <class Backend, class KindConfig>
NativeIdentity portableNativeIdentity(const KindConfig& config)
{
    return detail::portableNativeIdentity<Backend, KindConfig>(
        config, detail::HasPortableNativeIdentity<Backend, KindConfig>{});
}

/*! @brief Build one selected provider backend from a portable kind config. */
template <class KindIBus, class Backend, class VariantConfig, class KindConfig, class Prepare>
result_t<std::unique_ptr<KindIBus>> makePortableBackend(const LocalResourceContext& resources, const KindConfig& config,
                                                        Prepare&& prepare)
{
    VariantConfig selected{};
    static_cast<KindConfig&>(selected) = config;
    auto prepared                      = prepare(selected);
    if (!prepared.has_value()) {
        return lhal::v2::make_unexpected(prepared.error());
    }

    std::unique_ptr<Backend> concrete{new (std::nothrow) Backend()};
    if (!concrete) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    concrete->bindLocalResources(resources);
    auto initialized = concrete->init(selected);
    if (!initialized.has_value()) {
        return lhal::v2::make_unexpected(initialized.error());
    }
    return std::unique_ptr<KindIBus>{std::move(concrete)};
}

template <class KindIBus, class Backend, class VariantConfig, class KindConfig>
result_t<std::unique_ptr<KindIBus>> makePortableBackend(const LocalResourceContext& resources, const KindConfig& config)
{
    return makePortableBackend<KindIBus, Backend, VariantConfig>(resources, config,
                                                                 [](VariantConfig&) -> result_t<void> { return {}; });
}

/*!
  @brief Build the registry bus of a native policy: a `Backend` behind the kind's facade.

  Both objects are allocated before `init(Backend&)` runs. `init` is where a
  driver is installed or a native resource is adopted, and nothing after it
  allocates: an allocation failure at that point would leave a started
  driver whose removal can fail in turn, with no bus left to retry it.
 */
template <class Facade, class Backend, class KindIBus, class KindConfig, class Init>
result_t<std::unique_ptr<IBus>> makeNativeFacade(const LocalResourceContext& resources, const KindConfig& config,
                                                 Init&& init)
{
    std::unique_ptr<Backend> concrete{new (std::nothrow) Backend()};
    std::unique_ptr<Facade> facade{new (std::nothrow) Facade()};
    if (!concrete || !facade) {
        return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
    }
    concrete->bindLocalResources(resources);
    facade->bindLocalResources(resources);
    auto initialized = init(*concrete);
    if (!initialized.has_value()) {
        return lhal::v2::make_unexpected(initialized.error());
    }
    std::unique_ptr<KindIBus> selected{concrete.release()};
    auto installed = facade->adoptPortableBackend(std::move(selected), config);
    if (!installed.has_value()) {
        return lhal::v2::make_unexpected(installed.error());
    }
    return std::unique_ptr<IBus>{std::move(facade)};
}

}  // namespace lhal::v2::bus

#endif  // LHAL_BUS_PORTABLE_FACTORY_HPP_
