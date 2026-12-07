// SPDX-License-Identifier: MIT

#ifndef LHAL_BUS_HAL_BINDING_HPP_
#define LHAL_BUS_HAL_BINDING_HPP_

#include "../error.hpp"
#include "../gpio/group.hpp"
#include "../service/service.hpp"
#include "./hal_backend.hpp"

#include <cstdint>
#include <memory>

namespace lhal::v2::bus {

/*!
  @brief Type-erased storage kept alive by a `Hal` after an external binding ends.

  `gpio::Pin` is a lightweight value handle holding a raw `IPort*`. When an
  external binding (such as a remote connection) is torn down, its port storage
  is detached and retained here until the owning `Hal` is destroyed.
 */
struct IRetiredStorage {
    virtual ~IRetiredStorage() = default;
    std::unique_ptr<IRetiredStorage> next;
};

/*!
  @brief Type-erased exclusive external binding owned by a `Hal`.

  `Hal` owns an `IHalBinding` without knowing any concrete transport or
  protocol type (e.g. remote sessions). External modules construct a concrete
  binding and transfer ownership into `Hal` via `Hal::bindExternal()`.
 */
struct IHalBinding {
    virtual ~IHalBinding() = default;

    /*! @brief Optional RTTI-free type tag for safe downcasting by the owning module. */
    virtual uint32_t bindingTypeTag(void) const
    {
        return 0;
    }

    /*! @brief Backend exposed through `Hal::I2C` / `SPI` / `UART` / `I2S` / `PDM`. */
    virtual IHalBackend& halBackend(void) = 0;

    /*! @brief Optional slot-0 GPIO provider for the bound device. */
    virtual const gpio::IGPIO* gpio(void) const
    {
        return nullptr;
    }

    /*! @brief Optional hook to wire device GPIO change events into `group` at `slot`. */
    virtual void bindGpioEvents(gpio::GPIOGroup&, types::gpio_slot_t)
    {
    }

    /*! @brief Optional background service registered in `Hal::Services`. */
    virtual service::IService* service(void)
    {
        return nullptr;
    }

    /*! @brief Stop event delivery / close underlying session before detach or destruction. */
    virtual result_t<void> closeSession(void)
    {
        return {};
    }

    /*!
      @brief Hook invoked when `closeDomainDetailed()` fails with `peer_unconfirmed`.

      Returns `true` if the binding closed its transport so `Hal` should retry
      closing the remaining buses locally and treat the `end()` attempt as mutated.
     */
    virtual bool onPeerUnconfirmedClose(void)
    {
        return false;
    }

    /*! @brief Transfer any port storage that must outlive this binding until `~Hal()`. */
    virtual std::unique_ptr<IRetiredStorage> releaseRetiredStorage(void)
    {
        return {};
    }
};

}  // namespace lhal::v2::bus

#endif  // LHAL_BUS_HAL_BINDING_HPP_
