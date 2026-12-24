// SPDX-License-Identifier: MIT

#ifndef LHAL_REMOTE_REMOTE_CONNECTION_HPP_
#define LHAL_REMOTE_REMOTE_CONNECTION_HPP_

#include "../bus/hal_binding.hpp"
#include "../data/stream.hpp"
#include "../gpio/group.hpp"
#include "../runtime/runtime.hpp"
#include "../service/service.hpp"
#include "./remote.hpp"
#include "./session_handle.hpp"

#include <atomic>
#include <cstdint>
#include <memory>
#include <utility>

namespace lhal {
namespace v2 {
class Hal;
}  // namespace v2
}  // namespace lhal

namespace lhal::v2::remote {

class RemoteBackend;
class RemoteSession;

constexpr uint32_t kRemoteBindingTag = 0x52454D31u;  // "REM1"

/*! @brief Type-erased owner for a connection's remote GPIO object.

  `gpio::Pin` is a small value handle containing a raw `IPort*`.  A Hal that
  replaces a remote connection therefore transfers this owner to its retired
  list instead of destroying the GPIO together with the transport.  The
  transport and its buffers are not retained: ports only share the separately
  closed `RemoteSessionHandle`.
 */
class RemoteGpioOwner : public bus::IRetiredStorage {
public:
    virtual ~RemoteGpioOwner()              = default;
    virtual const gpio::IGPIO* gpio() const = 0;
};

template <typename T>
class RemoteGpioOwnerModel final : public RemoteGpioOwner {
public:
    template <typename... Args>
    explicit RemoteGpioOwnerModel(Args&&... args) : _gpio(std::forward<Args>(args)...)
    {
    }

    const gpio::IGPIO* gpio() const override
    {
        return &_gpio;
    }

    T& value()
    {
        return _gpio;
    }

private:
    T _gpio;
};

struct PumpConfig {
    bool keepalive                 = false;
    uint32_t keepalive_interval_ms = 20;
};

struct RemoteConnectionState : public bus::IHalBinding {
    virtual ~RemoteConnectionState() = default;
    uint32_t bindingTypeTag(void) const override
    {
        return kRemoteBindingTag;
    }
    virtual RemoteSession& session()                             = 0;
    virtual std::shared_ptr<RemoteSessionHandle> sessionHandle() = 0;
    virtual RemoteBackend& backend()                             = 0;
    bus::IHalBackend& halBackend(void) override;
    virtual const Capabilities& capabilities() const = 0;
    service::IService* service() override
    {
        return nullptr;
    }
    const gpio::IGPIO* gpio() const override
    {
        return nullptr;
    }
    virtual std::unique_ptr<RemoteGpioOwner> releaseGpioOwnership()
    {
        return {};
    }
    void bindGpioEvents(gpio::GPIOGroup&, types::gpio_slot_t) override
    {
    }
    result_t<void> closeSession(void) override
    {
        auto handle = sessionHandle();
        if (handle != nullptr) {
            return handle->close();
        }
        return {};
    }
    bool onPeerUnconfirmedClose(void) override
    {
        auto handle = sessionHandle();
        return handle != nullptr && (handle->close().has_value() || handle->isClosing());
    }
    std::unique_ptr<bus::IRetiredStorage> releaseRetiredStorage(void) override
    {
        return releaseGpioOwnership();
    }

    result_t<size_t> pollSession();
    result_t<void> keepalive(const PumpConfig& cfg);

private:
    // Read before taking the session lease (the early-out in keepalive()),
    // so it must be atomic even though writes stay lease-serialized.
    std::atomic<uint32_t> _last_keepalive_ms{0};
};

/*! @brief Bind `hal` to a remote device named by `endpoint` ("uart:..." or "tcp:..."),
           or to the local device when `endpoint` is nullptr / "" / "local". */
[[nodiscard]] result_t<void> connect(Hal& hal, const char* endpoint, const DeviceConfig& cfg = {});

/*! @brief Bind `hal` to a remote peer over caller-provided byte streams. */
[[nodiscard]] result_t<void> connect(Hal& hal, data::StreamReader& reader, data::StreamWriter& writer,
                                     const DeviceConfig& cfg = {});

/*! @brief Whether `hal` currently owns a remote connection binding. */
bool hasRemoteConnection(const Hal& hal);

/*! @brief Borrowed low-level pointer to `hal`'s active RemoteSession, or nullptr. */
RemoteSession* session(Hal& hal);

/*! @brief Borrowed pointer to the negotiated peer Capabilities, or nullptr. */
const Capabilities* capabilities(const Hal& hal);

/*! @brief Drive remote keepalive (when enabled) and one service poll cycle on `hal`. */
result_t<bool> pump(Hal& hal, const PumpConfig& cfg = {});

}  // namespace lhal::v2::remote

#endif  // LHAL_REMOTE_REMOTE_CONNECTION_HPP_
