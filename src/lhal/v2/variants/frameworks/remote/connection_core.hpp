// SPDX-License-Identifier: MIT

#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_CONNECTION_CORE_HPP_
#define LHAL_V2_VARIANTS_FRAMEWORKS_REMOTE_CONNECTION_CORE_HPP_

#include "../../../hal/diag.hpp"
#include "../../../hal/remote/remote_connection.hpp"
#include "backend.hpp"
#include "detail_helpers.hpp"
#include "hal/gpio/gpio.hpp"
#include "session.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <new>

namespace lhal::v2::remote {

/*! @brief OS- and transport-neutral client protocol lifecycle for remote connections.

  Owns the framing/session/backend/GPIO projection over caller-provided
  StreamReader/StreamWriter and scratch buffers, so both POSIX transports
  (with optional WireDump/Tap decoration) and embedded transports share the
  exact same lifecycle.
 */
class RemoteConnectionCore final : private service::IService {
public:
    RemoteConnectionCore(RemoteConnectionState& owner, data::StreamReader& reader, data::StreamWriter& writer,
                         data::DataSpan rx_scratch, data::DataSpan tx_scratch, const char* transport_name = "remote")
        : _owner{owner},
          _transport_name{transport_name != nullptr ? transport_name : "remote"},
          _rx_scratch{rx_scratch},
          _tx_scratch{tx_scratch},
          _wire_src{reader, rx_scratch},
          _wire_snk{writer, tx_scratch}
    {
        (void)_transport_name;
    }

    ~RemoteConnectionCore()
    {
        close();
    }

    RemoteConnectionCore(const RemoteConnectionCore&)            = delete;
    RemoteConnectionCore& operator=(const RemoteConnectionCore&) = delete;

    result_t<void> initialize(const DeviceConfig& cfg)
    {
        if (_rx_scratch.data == nullptr || _rx_scratch.size == 0 || _tx_scratch.data == nullptr ||
            _tx_scratch.size == 0) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        constructSession(cfg);
        if (_session_handle == nullptr) {
            return lhal::v2::make_unexpected(error::error_t::OUT_OF_RESOURCE);
        }

        auto hello_r = sessPtr()->hello();
        if (!hello_r.has_value()) {
            return lhal::v2::make_unexpected(hello_r.error());
        }
        auto decoded = detail::decodeHelloCaps(sessPtr()->lastResponse());
        if (!decoded.has_value()) {
            return lhal::v2::make_unexpected(decoded.error());
        }
        _caps = decoded.value();
        LHAL_DIAG("%s hello ok proto_ver=%u has_gpio=%d bus_count=%zu gpio_port_count=%u gpio_pin_count=%u",
                  _transport_name, static_cast<unsigned>(_caps.proto_ver), _caps.has_gpio, _caps.bus_count,
                  static_cast<unsigned>(_caps.gpio_port_count), static_cast<unsigned>(_caps.gpio_pin_count));

        constructBackend();
        constructGPIO();
        return {};
    }

    void close()
    {
        if (_session_handle != nullptr) {
            (void)_session_handle->close();
        }
        destroyBackend();
        destroySession();
    }

    RemoteSession& session()
    {
        return *sessPtr();
    }

    std::shared_ptr<RemoteSessionHandle> sessionHandle()
    {
        return _session_handle;
    }

    RemoteBackend& backend()
    {
        return *_backend_ptr;
    }

    const Capabilities& capabilities() const
    {
        return _caps;
    }

    const gpio::IGPIO* gpio() const
    {
        return _gpio_owner != nullptr ? _gpio_owner->gpio() : nullptr;
    }

    std::unique_ptr<RemoteGpioOwner> releaseGpioOwnership()
    {
        _gpio = nullptr;
        return std::move(_gpio_owner);
    }

    service::IService* service()
    {
        return this;
    }

    void bindGpioEvents(gpio::GPIOGroup& group, types::gpio_slot_t slot)
    {
        if (_gpio != nullptr) {
            _gpio->bindEventGroup(&group, slot);
        }
    }

private:
    RemoteSession* sessPtr()
    {
        return reinterpret_cast<RemoteSession*>(_sess_storage);
    }

    void constructSession(const DeviceConfig& cfg)
    {
        destroySession();
        auto* session = new (_sess_storage) RemoteSession{_enc, _dec, _wire_src, _wire_snk};
        RemoteSession::Config session_cfg;
        session_cfg.response_timeout_ms = cfg.response_timeout_ms;
        session->setConfig(session_cfg);
        _session_ok     = true;
        _session_handle = session->sharedHandle();
    }

    void destroySession()
    {
        if (_session_ok) {
            if (_session_handle != nullptr) {
                (void)_session_handle->close();
            }
            sessPtr()->~RemoteSession();
            _session_ok = false;
            _session_handle.reset();
        }
    }

    void constructBackend()
    {
        destroyBackend();
        _backend_ptr = new (_backend_storage) RemoteBackend{_session_handle};
        _backend_ptr->setCapabilities(_caps);
        _backend_ok = true;
    }

    void destroyBackend()
    {
        if (_backend_ok) {
            _backend_ptr->~RemoteBackend();
            _backend_ptr = nullptr;
            _backend_ok  = false;
        }
    }

    void constructGPIO()
    {
        if (!_caps.has_gpio || _caps.gpio_port_count == 0) {
            return;
        }
        using Owner = RemoteGpioOwnerModel<RemoteGPIO>;
        auto* owner = new (std::nothrow)
            Owner{_session_handle, static_cast<types::gpio_slot_t>(0), _caps.gpio_port_count, _caps.gpio_pin_count};
        if (owner == nullptr) {
            LHAL_LOGW("remote", "%s gpio owner allocation failed; continuing without GPIO", _transport_name);
            return;
        }
        _gpio_owner.reset(owner);
        _gpio     = &owner->value();
        auto seed = _gpio->seedCache();
        if (!seed.has_value()) {
            LHAL_LOGW("remote", "%s gpio seedCache failed (%s); continuing without GPIO", _transport_name,
                      error::toString(seed.error()));
            _gpio_owner.reset();
            _gpio = nullptr;
            return;
        }
        sessPtr()->setEventHandler(&RemoteGPIO::onSessionEvent, _gpio);
        auto subscribe = _gpio->subscribeAll();
        if (!subscribe.has_value()) {
            LHAL_LOGW("remote", "%s gpio subscribeAll failed (%s); continuing without GPIO", _transport_name,
                      error::toString(subscribe.error()));
            sessPtr()->setEventHandler(nullptr, nullptr);
            _gpio_owner.reset();
            _gpio = nullptr;
        }
    }

    service::ServicePoll serviceImpl(const service::ServiceContext& ctx) override
    {
        (void)ctx;
        if (!_session_ok) {
            return {service::ServiceResult::Idle};
        }
        auto result = _owner.pollSession();
        if (!result.has_value()) {
            return {service::ServiceResult::Error};
        }
        const auto delta = service::nsecToFastTickCeil(1000000, service::fastTickFrequencyHz());
        return {result.value() != 0 ? service::ServiceResult::Progress : service::ServiceResult::Idle, delta};
    }

    RemoteConnectionState& _owner;
    const char* _transport_name;
    data::DataSpan _rx_scratch;
    data::DataSpan _tx_scratch;
    data::StreamSource _wire_src;
    data::StreamSink _wire_snk;
    data::MuxFrameEncoder _enc;
    data::MuxFrameDecoder _dec;
    alignas(RemoteSession) uint8_t _sess_storage[sizeof(RemoteSession)];
    bool _session_ok = false;
    alignas(RemoteBackend) uint8_t _backend_storage[sizeof(RemoteBackend)];
    RemoteBackend* _backend_ptr = nullptr;
    bool _backend_ok            = false;
    Capabilities _caps;
    RemoteGPIO* _gpio = nullptr;
    std::unique_ptr<RemoteGpioOwner> _gpio_owner;
    std::shared_ptr<RemoteSessionHandle> _session_handle;
};

}  // namespace lhal::v2::remote

#endif
