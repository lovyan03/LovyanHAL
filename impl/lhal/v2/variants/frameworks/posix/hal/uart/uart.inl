// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_UART_UART_INL
#define LHAL_V2_VARIANTS_FRAMEWORKS_POSIX_HAL_UART_UART_INL

#include "lhal/v2/variants/frameworks/posix/hal/uart/uart.hpp"
#include "lhal/v2/variants/frameworks/posix/hal/uart/write_drain.hpp"

#if LHAL_FRAMEWORK_HAS_POSIX && LHAL_CONFIG_POSIX_UART

#include "lhal/v2/hal/bus/transfer_drain.hpp"

#include <algorithm>
#include <cstdlib>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <new>
#include <string.h>
#include <time.h>
#include <poll.h>
#include <sys/stat.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

#if defined(__APPLE__)
// IOSSIOSPEED: set an arbitrary (non-B*) baud on macOS, whose termios only has
// B* constants up to B230400. Lets the variant reach 0.5/1/2/3 Mbaud etc.
#include <IOKit/serial/ioss.h>
#endif

#include "lhal/v2/hal/diag.hpp"
#include "lhal/v2/hal/resource_domain.hpp"

namespace lhal::v2::uart {

namespace {
namespace impl_posix {
// Independent finite bound for internal termination bookkeeping.
constexpr uint32_t kCleanupLockTimeoutMs = 1000;

// Map a numeric baud rate to a termios speed_t, returning false if this libc
// has no B* constant for it. Rates above the POSIX-standard set are #ifdef
// -guarded so the file compiles everywhere. Linux glibc/musl define
// B460800..B4000000, so those high rates take this path there. macOS termios
// stops at B230400; higher rates return false here and applyConfig() sets them
// via the IOSSIOSPEED ioctl instead (validated to 3 Mbaud against real hardware
// in host serial). Single source of truth for the table; Bus_posix::baudToSpeed() is a
// thin public wrapper over it for unit tests.
bool baudConstant(uint32_t baud, speed_t& out)
{
    switch (baud) {
        case 1200:
            out = B1200;
            return true;
        case 2400:
            out = B2400;
            return true;
        case 4800:
            out = B4800;
            return true;
        case 9600:
            out = B9600;
            return true;
        case 19200:
            out = B19200;
            return true;
        case 38400:
            out = B38400;
            return true;
        case 57600:
            out = B57600;
            return true;
        case 115200:
            out = B115200;
            return true;
        case 230400:
            out = B230400;
            return true;
#ifdef B460800
        case 460800:
            out = B460800;
            return true;
#endif
#ifdef B500000
        case 500000:
            out = B500000;
            return true;
#endif
#ifdef B576000
        case 576000:
            out = B576000;
            return true;
#endif
#ifdef B921600
        case 921600:
            out = B921600;
            return true;
#endif
#ifdef B1000000
        case 1000000:
            out = B1000000;
            return true;
#endif
#ifdef B1152000
        case 1152000:
            out = B1152000;
            return true;
#endif
#ifdef B1500000
        case 1500000:
            out = B1500000;
            return true;
#endif
#ifdef B2000000
        case 2000000:
            out = B2000000;
            return true;
#endif
#ifdef B2500000
        case 2500000:
            out = B2500000;
            return true;
#endif
#ifdef B3000000
        case 3000000:
            out = B3000000;
            return true;
#endif
#ifdef B3500000
        case 3500000:
            out = B3500000;
            return true;
#endif
#ifdef B4000000
        case 4000000:
            out = B4000000;
            return true;
#endif
        default:
            return false;
    }
}

bool sameConfig(const uart::AccessConfig& lhs, const uart::AccessConfig& rhs)
{
    return lhs.baud_rate == rhs.baud_rate && lhs.data_bits == rhs.data_bits && lhs.stop_bits == rhs.stop_bits &&
           lhs.parity == rhs.parity && lhs.invert == rhs.invert;
}

// Block until `fd` is readable / writable for up to `timeout_ms`.
// Returns >0 when ready, 0 on timeout, <0 on error. poll(2) has no
// FD_SETSIZE ceiling, so descriptors above that limit still wait correctly.
int waitFd(int fd, bool for_write, uint32_t timeout_ms)
{
    const bool forever = timeout_ms == types::TIMEOUT_FOREVER;
    struct timespec started {};
    ::clock_gettime(CLOCK_MONOTONIC, &started);
    const uint64_t deadline_ms =
        static_cast<uint64_t>(started.tv_sec) * 1000u + static_cast<uint64_t>(started.tv_nsec) / 1000000u + timeout_ms;
    bool polled = false;
    for (;;) {
        int timeout = -1;
        if (!forever) {
            struct timespec now {};
            ::clock_gettime(CLOCK_MONOTONIC, &now);
            const uint64_t now_ms =
                static_cast<uint64_t>(now.tv_sec) * 1000u + static_cast<uint64_t>(now.tv_nsec) / 1000000u;
            if (now_ms >= deadline_ms) {
                if (polled) {
                    return 0;
                }
                timeout = 0;  // a zero timeout still polls once
            } else {
                const uint64_t remaining = deadline_ms - now_ms;
                timeout = static_cast<int>(remaining > static_cast<uint64_t>(INT_MAX) ? INT_MAX : remaining);
            }
        }
        struct pollfd pfd {};
        pfd.fd      = fd;
        pfd.events  = static_cast<short>(for_write ? POLLOUT : POLLIN);
        const int r = ::poll(&pfd, 1, timeout);
        polled      = true;
        if (r < 0 && errno == EINTR) {
            continue;  // the loop recomputes the remaining budget
        }
        if (r == 0 && !forever) {
            // poll's own timeout was clamped to INT_MAX; keep waiting
            // until the real deadline (the loop head enforces it).
            continue;
        }
        if (r > 0 && (pfd.revents & POLLNVAL) != 0) {
            errno = EBADF;
            return -1;
        }
        return r;
    }
}

error::error_t posixIOError()
{
    return error::error_t::IO_ERROR;
}

constexpr uint16_t kNativeProvider = 0x0501;

bool portableConfigValid(const IBusConfig& cfg)
{
    return cfg.pin_tx == -1 && cfg.pin_rx == -1 && cfg.pin_rts == -1 && cfg.pin_cts == -1 &&
           cfg.rx_buffer_size <= UINT32_MAX && cfg.tx_buffer_size <= UINT32_MAX;
}

bus::BindingDescriptor makeBinding(const IBusConfig& cfg, bus::Ownership ownership, bus::NativeToken token,
                                   const NativeOptions& options)
{
    bus::BindingDescriptor binding;
    binding.provider         = kNativeProvider;
    binding.ownership        = ownership;
    binding.native_kind      = bus::NativeBindingKind::Native;
    binding.native           = token;
    binding.config_primary   = static_cast<uint32_t>(cfg.rx_buffer_size);
    binding.config_secondary = static_cast<uint32_t>(cfg.tx_buffer_size);
    binding.native_options   = static_cast<uint32_t>(options.tx_coalesce_bytes);
    return binding;
}

result_t<bus::NativeIdentity> identityForFd(int fd)
{
    struct stat st {};
    if (fd < 0 || ::fstat(fd, &st) != 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return bus::NativeIdentity::make(
        bus::NativeIdentityKind::PosixDevice,
        {static_cast<uint64_t>(st.st_dev), static_cast<uint64_t>(st.st_ino), static_cast<uint64_t>(st.st_rdev)});
}

int duplicateFd(int fd)
{
#ifdef F_DUPFD_CLOEXEC
    int duplicate = ::fcntl(fd, F_DUPFD_CLOEXEC, 0);
    if (duplicate >= 0 || errno != EINVAL) {
        return duplicate;
    }
#endif
    return ::dup(fd);
}

bool borrowedFdReady(int fd)
{
    struct termios settings {};
    const int flags = ::fcntl(fd, F_GETFL);
    if (flags < 0 || ::tcgetattr(fd, &settings) != 0) {
        return false;
    }
    const bool can_write = (flags & O_ACCMODE) != O_RDONLY;
    if (can_write && (flags & O_NONBLOCK) == 0) {
        return false;
    }
    // Byte I/O needs raw input/output and the HAL controls read deadlines.
    // Line speed, parity and word shape remain under the lender's control.
    auto raw = settings;
    ::cfmakeraw(&raw);
    return settings.c_iflag == raw.c_iflag && settings.c_oflag == raw.c_oflag && settings.c_lflag == raw.c_lflag &&
           settings.c_cc[VMIN] == 0 && settings.c_cc[VTIME] == 0;
}

// The descriptor this acquisition owns until a backend adopts it.
struct PendingFd {
    int fd = -1;

    ~PendingFd()
    {
        if (fd >= 0) {
            ::close(fd);
        }
    }

    void dismiss()
    {
        fd = -1;
    }
};

result_t<bus::BusHandleToken> acquireBoundFd(bus::IHalBackend& hal_backend, const IBusConfig& cfg, int owned_fd,
                                             bus::Ownership ownership, const NativeOptions& options,
                                             bool* created = nullptr)
{
    PendingFd pending;
    pending.fd = owned_fd;
    if (!portableConfigValid(cfg) || options.tx_coalesce_bytes > NativeOptions::kMaxTxCoalesceBytes) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    const auto* domain = hal_backend.localResourceDomain();
    if (domain == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    if (ownership == bus::Ownership::Borrowed && !borrowedFdReady(owned_fd)) {
        LHAL_LOGW("uart", "Configure borrowed NativeFd for raw I/O with VMIN=VTIME=0 and O_NONBLOCK for TX");
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto identity = identityForFd(owned_fd);
    if (!identity.has_value()) {
        return lhal::v2::make_unexpected(identity.error());
    }
    auto claimed = domain->claimNative(identity.value());
    if (!claimed.has_value()) {
        return lhal::v2::make_unexpected(claimed.error());
    }
    // Returned at scope exit unless the registry takes it for a new bus.
    bus::NativeClaim claim = std::move(claimed.value());

    // The device fixes its own wiring, so the bus is always keyed by the device.
    auto key = bus::ResourceKey::makeToken(types::bus_kind_t::UART, bus::ResourceTag::Native, claim.token(),
                                           static_cast<uint32_t>(bus::NativeIdentityKind::PosixDevice));
    if (!key.has_value()) {
        return lhal::v2::make_unexpected(key.error());
    }
    const auto binding = makeBinding(cfg, ownership, claim.token(), options);
    auto acquired      = bus::detail::acquireInBackendDomain(
        hal_backend, key.value(), binding, claim,
        [&cfg](bus::IBus& existing) -> result_t<void> {
            if (!BusTraits::configCompatible(static_cast<const IBusConfig&>(existing.getConfig()), cfg)) {
                return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
            }
            return {};
        },
        [&]() {
            return bus::makeNativeFacade<Bus, Bus_posix, IBus, IBusConfig>(
                hal_backend.localResources(), cfg, [&](Bus_posix& concrete) -> result_t<void> {
                    auto adopted = concrete.adoptOwnedNative(pending.fd, cfg, options.tx_coalesce_bytes,
                                                                  ownership == bus::Ownership::Borrowed);
                    if (adopted.has_value()) {
                        // The backend closes the descriptor from here on.
                        pending.dismiss();
                    }
                    return adopted;
                });
        },
        created);
    if (!acquired.has_value()) {
        return lhal::v2::make_unexpected(acquired.error());
    }
    return acquired.value();
}

}  // namespace impl_posix
}  // namespace

bool Bus_posix::baudToSpeed(uint32_t baud, uint32_t& out_speed)
{
    speed_t s = 0;
    if (!impl_posix::baudConstant(baud, s)) {
        return false;
    }
    out_speed = static_cast<uint32_t>(s);
    return true;
}

Bus_posix::~Bus_posix()
{
    (void)teardownBackend();
}

result_t<void> Bus_posix::init(const IBusConfig& config)
{
    (void)config;
    return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
}

result_t<void> Bus_posix::initOwnedDirect(int fd, const IBusConfig& config, const NativeOptions& options, bool borrowed)
{
    if (fd < 0 || options.tx_coalesce_bytes > kCoalesceCapacity) {
        if (fd >= 0) {
            (void)::close(fd);
        }
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    if (borrowed && !impl_posix::borrowedFdReady(fd)) {
        (void)::close(fd);
        LHAL_LOGW("uart", "Configure borrowed NativeFd for raw I/O with VMIN=VTIME=0 and O_NONBLOCK for TX");
        return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
    }
    auto reset = resetForInitialization();
    if (!reset.has_value()) {
        (void)::close(fd);
        return reset;
    }
    _config            = config;
    _fd                = fd;
    _borrowed_settings = borrowed;
    _owns_fd           = true;
    _begun             = false;
    _tx_coalesce       = options.tx_coalesce_bytes;

    uart::AccessConfig access_config = makeUnconfiguredAccessConfig<uart::AccessConfig>();
    auto applied                     = applyConfig(nullptr, Channel::None, access_config);
    if (!applied.has_value()) {
        (void)resetForInitialization();
        return applied;
    }
    auto initialized = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        (void)resetForInitialization();
    }
    return initialized;
}

result_t<void> Bus_posix::init(const IBusConfig& config, native::Borrowed<NativeFd> policy)
{
    return initOwnedDirect(impl_posix::duplicateFd(policy.resource().value), config, NativeOptions{}, true);
}

result_t<void> Bus_posix::init(const IBusConfig& config, native::Managed<NativePath> policy)
{
    auto arguments = std::move(policy).arguments();
    return init(config, native::managed(std::get<0>(arguments), NativeOptions{}));
}

result_t<void> Bus_posix::init(const IBusConfig& config, native::Managed<NativePath, NativeOptions> policy)
{
    auto arguments          = std::move(policy).arguments();
    const NativePath path   = std::get<0>(arguments);
    const NativeOptions opt = std::get<1>(arguments);
    if (path.value.empty()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    const int fd = ::open(path.value.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        return lhal::v2::make_unexpected(impl_posix::posixIOError());
    }
    return initOwnedDirect(fd, config, opt);
}

bus::CloseOutcome Bus_posix::closeBackend(void)
{
    return teardownBackend();
}

bus::CloseOutcome Bus_posix::teardownBackend(void)
{
    auto locked = _state_mutex.lock(types::TIMEOUT_FOREVER);
    if (!locked.has_value()) {
        return bus::CloseOutcome::noMutation(locked.error());
    }
    runtime::ScopedUnlock state_unlock{_state_mutex};

    if (_original_termios_valid && _fd >= 0) {
        if (::tcsetattr(_fd, TCSANOW, &_original_termios) != 0) {
            return bus::CloseOutcome::noMutation(impl_posix::posixIOError());
        }
        _original_termios_valid = false;
    }
    if (_owns_fd && _fd >= 0) {
        if (::close(_fd) != 0) {
            // POSIX leaves descriptor state unspecified for some close
            // failures (notably EINTR). Never retry close on a number the OS
            // may already have reused. The registry keeps the device identity
            // claimed while this bus stays quarantined.
            _fd      = -1;
            _owns_fd = false;
            _begun   = false;
            _co_used = 0;
            resetReadDrainState();
            return bus::CloseOutcome::partialOrUnknown(impl_posix::posixIOError());
        }
    }
    // A legacy attached descriptor remains caller-owned and is only detached.
    _fd      = -1;
    _owns_fd = false;
    _begun   = false;
    _co_used = 0;
    resetReadDrainState();
    // Preserve the init-time coalescing policy across attach(fd), as before.
    return bus::CloseOutcome::success();
}

result_t<void> Bus_posix::resetForInitialization(void)
{
    auto outcome = teardownBackend();
    if (outcome.disposition == bus::CloseDisposition::Success) {
        return {};
    }
    if (outcome.disposition == bus::CloseDisposition::PartialOrUnknown) {
        quarantineLifecycleAfterPartialTeardown();
    }
    return lhal::v2::make_unexpected(outcome.error_code);
}

result_t<void> Bus_posix::adoptOwnedNative(int fd, const IBusConfig& config, size_t tx_coalesce_bytes, bool borrowed)
{
    if (fd < 0 || tx_coalesce_bytes > kCoalesceCapacity) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    auto reset = resetForInitialization();
    if (!reset.has_value()) {
        return reset;
    }
    _fd                = fd;
    _borrowed_settings = borrowed;
    _owns_fd           = true;
    _begun             = false;
    _config            = config;
    _tx_coalesce       = tx_coalesce_bytes;
    auto initialized   = markInitializationSucceeded(false);
    if (!initialized.has_value()) {
        // Do not tear down here: teardown would close the new descriptor,
        // which the caller's PendingFd still owns and would close again.
        // Leave ownership with the caller by dropping only our reference.
        _owns_fd = false;
        _fd      = -1;
        _begun   = false;
        return initialized;
    }
    return {};
}

result_t<bus::BusHandleToken> NativeProvider<native::Borrowed<NativeFd>>::acquire(bus::IHalBackend& backend,
                                                                                  const IBusConfig& cfg,
                                                                                  native::Borrowed<NativeFd> policy,
                                                                                  bool* created)
{
    if (backend.localResourceDomain() == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    const int duplicate = impl_posix::duplicateFd(policy.resource().value);
    if (duplicate < 0) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    return impl_posix::acquireBoundFd(backend, cfg, duplicate, bus::Ownership::Borrowed, NativeOptions{}, created);
}

result_t<bus::BusHandleToken> NativeProvider<native::Managed<NativePath>>::acquire(bus::IHalBackend& backend,
                                                                                   const IBusConfig& cfg,
                                                                                   native::Managed<NativePath> policy,
                                                                                   bool* created)
{
    auto arguments = std::move(policy).arguments();
    return NativeProvider<native::Managed<NativePath, NativeOptions>>::acquire(
        backend, cfg, native::managed(std::get<0>(arguments), NativeOptions{}), created);
}

result_t<bus::BusHandleToken> NativeProvider<native::Managed<NativePath, NativeOptions>>::acquire(
    bus::IHalBackend& backend, const IBusConfig& cfg, native::Managed<NativePath, NativeOptions> policy, bool* created)
{
    if (backend.localResourceDomain() == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
    }
    auto arguments          = std::move(policy).arguments();
    const NativePath path   = std::get<0>(arguments);
    const NativeOptions opt = std::get<1>(arguments);
    if (path.value.empty()) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    char canonical[PATH_MAX];
    if (::realpath(path.value.c_str(), canonical) == nullptr) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    const int fd = ::open(canonical, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        LHAL_LOGE("uart", "open for managed NativePath failed: errno=%d", errno);
        return lhal::v2::make_unexpected(impl_posix::posixIOError());
    }
    return impl_posix::acquireBoundFd(backend, cfg, fd, bus::Ownership::Managed, opt, created);
}

uint32_t Bus_posix::reconfigSkips()
{
    if (!_state_mutex.lock(types::TIMEOUT_FOREVER).has_value()) {
        return 0;
    }
    runtime::ScopedUnlock state_unlock{_state_mutex};
    return _reconfig_skips;
}

result_t<void> Bus_posix::beginOperationBackend(bus::OperationContext<uart::AccessConfig>& context)
{
    const Channel entered = context.runtime.mode == bus::OperationMode::Tx ? Channel::Tx : Channel::Rx;
    return applyConfig(operationOwner(context), entered, context.config,
                       bus::remainingTimeout(context.runtime, service::sharedNowUs()));
}

result_t<void> Bus_posix::recoverAccessBackend(const bus::OperationRuntime& runtime)
{
    return flushCoalesced(bus::remainingTimeout(runtime, service::sharedNowUs()));
}

result_t<void> Bus_posix::endOperationBackend(bus::OperationContext<uart::AccessConfig>& context)
{
    if (context.runtime.mode != bus::OperationMode::Tx) {
        context.runtime.ending = bus::EndState::NotRun;
        return {};
    }

    auto result = [&]() -> result_t<void> {
        if (context.runtime.mode != bus::OperationMode::Tx) {
            return {};
        }
        bool internal_wait_timed_out = false;
        auto flushed =
            flushCoalesced(bus::detail::waitMilliseconds(context.config.write_timeout), &internal_wait_timed_out);
        if (internal_wait_timed_out) {
            // The state lock is cleanup bookkeeping; data-drain timeouts remain operation errors.
            context.runtime.ending       = bus::EndState::Stuck;
            context.runtime.ending_error = error::error_t::TIMEOUT_ERROR;
        }
        return flushed;
    }();
    if (context.runtime.ending != bus::EndState::Stuck) {
        // Non-lock failures here are data-drain I/O errors; the bus itself
        // remains usable for the next Access.
        context.runtime.ending = bus::EndState::Released;
    }
    return result;
}

result_t<void> Bus_posix::applyConfig(bus::IAccessor* owner, Channel entered, const uart::AccessConfig& cfg,
                                      uint32_t timeout_ms)
{
    const char* reason = nullptr;
    unsigned skips     = 0;
    auto result        = [&]() -> result_t<void> {
        auto locked = _state_mutex.lock(timeout_ms);
        if (!locked.has_value()) {
            return lhal::v2::make_unexpected(locked.error());
        }
        runtime::ScopedUnlock state_unlock{_state_mutex};

        if (_fd < 0) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_STATE);
        }

        if (_borrowed_settings) {
            return {};
        }
        if (cfg.baud_rate == 0 || cfg.data_bits != 8 || (cfg.stop_bits != 1 && cfg.stop_bits != 2)) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
        if (cfg.invert) {
            return lhal::v2::make_unexpected(error::error_t::UNSUPPORTED);
        }

        if (!_begun) {
            // First apply on this fd: no other owner can be mid-transfer yet
            // (spec/design/uart.md), so no quiescence gate is needed.
            return applyConfigLocked(cfg);
        }
        if (impl_posix::sameConfig(_applied_cfg, cfg)) {
            return {};
        }

        if (owner == nullptr) {
            // The public beginOperation path checks the owner before dispatch.
            // Internal reconfiguration still needs it to prove quiescence.
            skips  = ++_reconfig_skips;
            reason = "no accessor identity";
            return lhal::v2::make_unexpected(error::error_t::BUSY);
        }

        // Reconfigure: apply only when the opposite channel is quiescent for
        // `owner` (spec/design/uart.md; IBus::tryAcquireOppositeChannel is the
        // sanctioned exception to the channel-lock -> state-mutex ordering).
        auto& ibus = static_cast<IBus&>(owner->getBus());
        auto grant = ibus.tryAcquireOppositeChannel(owner, entered);
        if (!grant.granted) {
            skips  = ++_reconfig_skips;
            reason = "opposite channel busy";
            return lhal::v2::make_unexpected(error::error_t::BUSY);
        }
        // The retained suffix belongs to the previous write. Flush it under
        // that write's policy before changing the line settings.
        auto flushed = flushCoalescedLocked(bus::detail::waitMilliseconds(_applied_cfg.write_timeout));
        if (!flushed.has_value()) {
            ibus.releaseOppositeChannel(owner, grant);
            return flushed;
        }
        auto applied = applyConfigLocked(cfg);
        ibus.releaseOppositeChannel(owner, grant);
        return applied;
    }();
    if (reason != nullptr) {
        LHAL_DIAG("uart reconfig rejected: %s (skips=%u)", reason, skips);
    }
    (void)skips;
    return result;
}

result_t<void> Bus_posix::applyConfigLocked(const uart::AccessConfig& cfg)
{
    speed_t speed          = 0;
    const bool have_bconst = impl_posix::baudConstant(cfg.baud_rate, speed);
#if !defined(__APPLE__)
    // Linux/other: only rates that have a termios B* constant are supported.
    // glibc/musl provide B460800..B4000000, covering the standard high rates.
    if (!have_bconst) {
        return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
#endif

    struct termios tio;
    if (::tcgetattr(_fd, &tio) != 0) {
        return lhal::v2::make_unexpected(impl_posix::posixIOError());
    }
    if (!_original_termios_valid) {
        _original_termios       = tio;
        _original_termios_valid = true;
    }
    ::cfmakeraw(&tio);
    // A rate without a B* constant (macOS high baud) gets a placeholder here; the
    // real integer speed is applied via IOSSIOSPEED after tcsetattr() below.
    const speed_t cfspeed = have_bconst ? speed : static_cast<speed_t>(B9600);
    ::cfsetispeed(&tio, cfspeed);
    ::cfsetospeed(&tio, cfspeed);

    tio.c_cflag &= ~static_cast<tcflag_t>(CSIZE);
    tio.c_cflag |= static_cast<tcflag_t>(CS8);
    if (cfg.stop_bits == 2) {
        tio.c_cflag |= static_cast<tcflag_t>(CSTOPB);
    } else {
        tio.c_cflag &= ~static_cast<tcflag_t>(CSTOPB);
    }
    switch (cfg.parity) {
        case uart::parity_t::None:
            tio.c_cflag &= ~static_cast<tcflag_t>(PARENB);
            break;
        case uart::parity_t::Even:
            tio.c_cflag |= static_cast<tcflag_t>(PARENB);
            tio.c_cflag &= ~static_cast<tcflag_t>(PARODD);
            break;
        case uart::parity_t::Odd:
            tio.c_cflag |= static_cast<tcflag_t>(PARENB);
            tio.c_cflag |= static_cast<tcflag_t>(PARODD);
            break;
        default:
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
    }
    tio.c_cflag |= static_cast<tcflag_t>(CLOCAL | CREAD);
    // Non-blocking semantics; timeouts are enforced by impl_posix::waitFd()/poll().
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 0;

    if (::tcsetattr(_fd, TCSANOW, &tio) != 0) {
        return lhal::v2::make_unexpected(impl_posix::posixIOError());
    }
#if defined(__APPLE__)
    // Set a baud that termios has no B* constant for (e.g. 0.5/1/2/3 Mbaud).
    // Must follow tcsetattr(), which would otherwise reset the line speed.
    if (!have_bconst) {
        speed_t real = static_cast<speed_t>(cfg.baud_rate);
        if (::ioctl(_fd, IOSSIOSPEED, &real) != 0) {
            return lhal::v2::make_unexpected(error::error_t::INVALID_ARGUMENT);
        }
    }
#endif
    // Managed descriptors use nonblocking I/O.
    int flags = ::fcntl(_fd, F_GETFL, 0);
    if (flags >= 0) {
        (void)::fcntl(_fd, F_SETFL, flags | O_NONBLOCK);
    }
    // Deliberately no tcflush() here: discarding pending RX would drop bytes a
    // peer already sent before this (re)configure. Stale-input draining, if
    // ever wanted, belongs to the caller.

    _applied_cfg = cfg;
    _begun       = true;
    return {};
}

result_t<size_t> Bus_posix::rawWrite(const uint8_t* data, size_t len, uint32_t timeout_ms)
{
    auto drained = posix_detail::drainWrite(
        len, timeout_ms,
        [&](size_t offset, size_t remaining) {
            const ssize_t written = ::write(_fd, data + offset, remaining);
            if (written >= 0) {
                return posix_detail::WriteAttempt{posix_detail::WriteAttemptKind::Accepted,
                                                  static_cast<size_t>(written)};
            }
            if (errno == EINTR) {
                return posix_detail::WriteAttempt{posix_detail::WriteAttemptKind::Interrupted, 0};
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                return posix_detail::WriteAttempt{posix_detail::WriteAttemptKind::WouldBlock, 0};
            }
            return posix_detail::WriteAttempt{posix_detail::WriteAttemptKind::Failed, 0};
        },
        [&](uint32_t remaining_ms) {
            const int waited = impl_posix::waitFd(_fd, true, remaining_ms);
            return waited > 0    ? posix_detail::WaitOutcome::Ready
                   : waited == 0 ? posix_detail::WaitOutcome::TimedOut
                                 : posix_detail::WaitOutcome::Failed;
        },
        [] { return runtime::millis(); });
    if (drained.failed) {
        return lhal::v2::make_unexpected(impl_posix::posixIOError());
    }
    if (len != 0 && drained.accepted == 0) return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
    return drained.accepted;
}

result_t<void> Bus_posix::flushCoalescedLocked(uint32_t timeout_ms)
{
    if (_co_used == 0) {
        return {};
    }
    const size_t pending = _co_used;
    // rawWrite runs while _state_mutex is still held (the accepted
    // trade-off — see spec/design/uart.md — a concurrent RX-side flush call
    // waits up to write_timeout behind this write instead of racing it).
    auto w = rawWrite(_co_buf, pending, timeout_ms);
    if (!w.has_value()) {
        return lhal::v2::make_unexpected(w.error());
    }
    if (w.value() > pending) {
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    if (w.value() != 0) {
        const size_t remaining = pending - w.value();
        ::memmove(_co_buf, _co_buf + w.value(), remaining);
        _co_used = remaining;
    }
    if (_co_used != 0) {
        // The prefix is already in the kernel TX queue. Keep only the suffix:
        // the next flush resumes from its exact retry boundary.
        return lhal::v2::make_unexpected(error::error_t::IO_ERROR);
    }
    return {};
}

result_t<void> Bus_posix::flushCoalesced(uint32_t timeout_ms, bool* internal_wait_timed_out)
{
    if (internal_wait_timed_out != nullptr) {
        *internal_wait_timed_out = false;
    }
    // End-of-access housekeeping has its own finite lock bound. Ordinary
    // I/O lock waits share the write budget of the flush.
    // A budget that ran dry during the lock wait still allows one
    // non-blocking flush attempt (write_drain.hpp waits only on WouldBlock).
    const uint32_t started_ms = runtime::millis();
    auto locked =
        _state_mutex.lock(internal_wait_timed_out != nullptr ? impl_posix::kCleanupLockTimeoutMs : timeout_ms);
    if (!locked.has_value()) {
        if (internal_wait_timed_out != nullptr) {
            *internal_wait_timed_out = locked.error() == error::error_t::TIMEOUT_ERROR;
        }
        return lhal::v2::make_unexpected(locked.error());
    }
    runtime::ScopedUnlock state_unlock{_state_mutex};
    return flushCoalescedLocked(internal_wait_timed_out != nullptr
                                    ? timeout_ms
                                    : bus::remainingTimeout(started_ms, timeout_ms, runtime::millis()));
}

result_t<size_t> Bus_posix::writeBackend(bus::OperationContext<uart::AccessConfig>& context, data::Source* src,
                                         size_t len)
{
    const auto& cfg  = context.config;
    const size_t cap = _tx_coalesce == 0 ? 0 : std::min(_tx_coalesce, kCoalesceCapacity);
    // Streaming drain (bus/transfer_drain.hpp) with the coalescing policy in
    // the chunk callable; the shared loop owns the peek/advance ordering and
    // the progress-vs-error policy.
    //
    // No tcdrain(): the bytes are handed to the OS write buffer here, and
    // draining the line discipline can block indefinitely on a pty (the
    // loopback used by tests). Flushing the physical UART FIFO is the OS
    // driver's job; callers that need a hard drain can add one out of band.
    auto drained =
        bus::drainSourceStreaming(src, len, [&](data::ConstDataSpan span, size_t) -> result_t<bus::StreamChunkOutcome> {
            if (cap == 0 || span.size >= cap) {
                // Write-through (coalescing off, or the span alone fills a
                // batch). flushCoalesced() (self-locking) drains any stale
                // coalesced bytes first; this rawWrite of the NEW span is
                // deliberately NOT under _state_mutex (only
                // _co_buf/_co_used need it).
                auto f = flushCoalesced(bus::detail::waitMilliseconds(cfg.write_timeout));
                if (!f.has_value()) {
                    return lhal::v2::make_unexpected(f.error());
                }
                auto w = rawWrite(span.data, span.size, bus::detail::waitMilliseconds(cfg.write_timeout));
                if (!w.has_value()) {
                    return lhal::v2::make_unexpected(w.error());
                }
                if (*w == 0) return lhal::v2::make_unexpected(error::error_t::TIMEOUT_ERROR);
                // A short raw write means the write timeout hit: stop and
                // report the short write instead of stacking another window.
                return bus::StreamChunkOutcome{w.value(), w.value() < span.size};
            }
            // Coalesce-buffer append: capacity check + optional flush +
            // memcpy + size update must be one atomic step against a
            // concurrent RX-side flushCoalesced() call.
            auto locked = _state_mutex.lock(bus::detail::waitMilliseconds(cfg.write_timeout));
            if (!locked.has_value()) {
                return lhal::v2::make_unexpected(locked.error());
            }
            runtime::ScopedUnlock state_unlock{_state_mutex};
            if (_co_used + span.size > cap) {
                auto f = flushCoalescedLocked(bus::detail::waitMilliseconds(cfg.write_timeout));
                if (!f.has_value()) {
                    return lhal::v2::make_unexpected(f.error());
                }
            }
            ::memcpy(_co_buf + _co_used, span.data, span.size);
            _co_used += span.size;
            return bus::StreamChunkOutcome{span.size, false};
        });
    context.runtime.transfer_progress = drained.sent;
    return drained.publicResult();
}

result_t<size_t> Bus_posix::rawRead(uint8_t* buf, size_t len, uint32_t timeout_ms)
{
    int ready = impl_posix::waitFd(_fd, false, timeout_ms);
    if (ready < 0) {
        return lhal::v2::make_unexpected(impl_posix::posixIOError());
    }
    if (ready == 0) {
        return static_cast<size_t>(0);
    }
    ssize_t n = ::read(_fd, buf, len);
    if (n < 0) {
        if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
            return static_cast<size_t>(0);
        }
        return lhal::v2::make_unexpected(impl_posix::posixIOError());
    }
    return static_cast<size_t>(n);
}

result_t<size_t> Bus_posix::rawReadableBytes()
{
    int avail = 0;
    if (::ioctl(_fd, FIONREAD, &avail) != 0 || avail < 0) {
        return lhal::v2::make_unexpected(impl_posix::posixIOError());
    }
    return static_cast<size_t>(avail);
}

result_t<size_t> Bus_posix::readBackend(bus::OperationContext<uart::AccessConfig>& context, data::Sink* dst, size_t len)
{
    const auto& cfg = context.config;
    auto flushed    = flushCoalesced(bus::detail::waitMilliseconds(cfg.write_timeout));
    if (!flushed.has_value()) {
        return lhal::v2::make_unexpected(flushed.error());
    }
    return Bus_streaming::readBackend(context, dst, len);
}

result_t<size_t> Bus_posix::readableBytesBackend(bus::OperationContext<uart::AccessConfig>& context)
{
    const auto& cfg = context.config;
    auto flushed    = flushCoalesced(bus::detail::waitMilliseconds(cfg.write_timeout));
    if (!flushed.has_value()) {
        return lhal::v2::make_unexpected(flushed.error());
    }
    return Bus_streaming::readableBytesBackend(context);
}

}  // namespace lhal::v2::uart

#endif  // LHAL_FRAMEWORK_HAS_POSIX && LHAL_CONFIG_POSIX_UART

#endif
