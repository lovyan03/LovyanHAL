// SPDX-License-Identifier: MIT
#ifndef LHAL_DETAIL_BSD_TCP_INL
#define LHAL_DETAIL_BSD_TCP_INL

#include "lhal/v2/variants/frameworks/bsd/hal/tcp/bsd_tcp.hpp"

#if LHAL_DETAIL_BSD_TCP_AVAILABLE

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#if defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif

namespace lhal::v2::detail {

namespace {

using error_t = ::lhal::v2::error::error_t;

// SIGPIPE suppression per send where the flag exists (Linux); harmless
// where it is a no-op (lwIP) — macOS/BSD use the per-socket option in
// configureSocket instead. MSG_DONTWAIT forces the non-blocking probe
// per call: lwIP has been seen ignoring O_NONBLOCK set through the VFS
// fcntl on accepted sockets (QEMU eth lane), so the flag on
// the call itself is the reliable form.
#if defined(MSG_NOSIGNAL)
constexpr int kSendFlags = MSG_NOSIGNAL | MSG_DONTWAIT;
#else
constexpr int kSendFlags = MSG_DONTWAIT;
#endif
constexpr int kRecvFlags = MSG_DONTWAIT;

// One pacing step while polling a non-blocking socket. read()/write()
// poll instead of waiting in select(): on ESP-IDF the vfs select()
// timeout is armed through an esp_timer one-shot alarm that Espressif
// QEMU's esp32 machine never delivers, so a 2 ms wait blocks forever
// (qemu lane). Non-blocking recv/send probes behave the
// same on lwIP, QEMU and POSIX hosts.
inline void sleepPollTick()
{
#if defined(ESP_PLATFORM)
    vTaskDelay(1);
#else
    ::usleep(1000);
#endif
}

}  // namespace

int waitFd(int fd, bool for_write, uint32_t timeout_ms)
{
    const uint64_t deadline = monotonicMs() + timeout_ms;
    for (;;) {
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(fd, &fds);
        const uint64_t now      = monotonicMs();
        const uint32_t remained = now < deadline ? static_cast<uint32_t>(deadline - now) : 0;
        struct timeval tv;
        tv.tv_sec   = static_cast<time_t>(remained / 1000);
        tv.tv_usec  = static_cast<suseconds_t>((remained % 1000) * 1000);
        const int r = ::select(fd + 1, for_write ? nullptr : &fds, for_write ? &fds : nullptr, nullptr, &tv);
        if (r < 0 && errno == EINTR) {
            continue;
        }
        return r;
    }
}

uint64_t monotonicMs()
{
    struct timespec ts;
    (void)::clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000u + static_cast<uint64_t>(ts.tv_nsec) / 1000000u;
}

::lhal::v2::error::error_t BsdTcpStream::configureSocket(int fd)
{
    int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) != 0) {
        return error_t::IO_ERROR;
    }
    // Best-effort options — rationale in the class doc (bsd_tcp.hpp).
    int one = 1;
    (void)::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
#if defined(SO_NOSIGPIPE)
    (void)::setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
    // SO_KEEPALIVE itself is portable; only the tuning knobs differ by
    // platform. The idle option is TCP_KEEPIDLE on Linux/lwIP but
    // TCP_KEEPALIVE on Darwin/BSD -- gating everything on the Linux
    // spelling used to skip keepalive entirely on macOS.
    (void)::setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
#if defined(TCP_KEEPIDLE)
    {
        int idle = 5;
        (void)::setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
    }
#elif defined(TCP_KEEPALIVE)
    {
        int idle = 5;
        (void)::setsockopt(fd, IPPROTO_TCP, TCP_KEEPALIVE, &idle, sizeof(idle));
    }
#endif
#if defined(TCP_KEEPINTVL)
    {
        int interval = 3;
        (void)::setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof(interval));
    }
#endif
#if defined(TCP_KEEPCNT)
    {
        int count = 3;
        (void)::setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof(count));
    }
#endif
    return error_t::OK;
}

::lhal::v2::error::error_t BsdTcpStream::connect(const char* host, uint16_t port, uint32_t timeout_ms)
{
    close();
    if (host == nullptr || host[0] == '\0' || port == 0) {
        return error_t::INVALID_ARGUMENT;
    }

    char port_str[8];
    ::snprintf(port_str, sizeof(port_str), "%u", static_cast<unsigned>(port));
    struct addrinfo hints = {};
    hints.ai_family       = AF_UNSPEC;  // IPv4 and IPv6 alike
    hints.ai_socktype     = SOCK_STREAM;
    struct addrinfo* res  = nullptr;
    if (::getaddrinfo(host, port_str, &hints, &res) != 0 || res == nullptr) {
        return error_t::IO_ERROR;
    }

    const uint64_t deadline = monotonicMs() + timeout_ms;
    error_t result          = error_t::IO_ERROR;
    bool first              = true;
    for (struct addrinfo* ai = res; ai != nullptr; ai = ai->ai_next) {
        if (!first && monotonicMs() >= deadline) {
            result = error_t::TIMEOUT_ERROR;
            break;
        }
        first  = false;
        int fd = ::socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
        if (fd < 0) {
            result = error_t::IO_ERROR;
            continue;
        }
        if (configureSocket(fd) != error_t::OK) {
            ::close(fd);
            result = error_t::IO_ERROR;
            continue;
        }
        int r = ::connect(fd, ai->ai_addr, static_cast<socklen_t>(ai->ai_addrlen));
        if (r != 0 && (errno == EINPROGRESS || errno == EINTR || errno == EALREADY)) {
            // Non-blocking connect: writability signals completion, then
            // SO_ERROR tells success from e.g. ECONNREFUSED. Do not re-call
            // connect() on EINTR, which would fail with EALREADY/EISCONN.
            int ready = 0;
#if defined(ESP_PLATFORM)
            // Poll with 0-timeout waitFd + vTaskDelay(1) to avoid ESP-IDF QEMU
            // select() esp_timer hang (see sleepPollTick()).
            for (;;) {
                ready = waitFd(fd, true, 0);
                if (ready != 0) {
                    break;
                }
                sleepPollTick();
                if (monotonicMs() >= deadline) {
                    break;
                }
            }
#else
            const uint64_t now      = monotonicMs();
            const uint32_t remained = now < deadline ? static_cast<uint32_t>(deadline - now) : 0;
            ready                   = waitFd(fd, true, remained);
#endif
            if (ready > 0) {
                int err       = 0;
                socklen_t len = sizeof(err);
                if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len) == 0 && err == 0) {
                    r = 0;
                } else {
                    result = error_t::IO_ERROR;
                }
            } else if (ready == 0) {
                result = error_t::TIMEOUT_ERROR;
            } else {
                result = error_t::IO_ERROR;
            }
        } else if (r != 0) {
            result = error_t::IO_ERROR;
        }
        if (r == 0) {
            _fd      = fd;
            _owns_fd = true;
            ::freeaddrinfo(res);
            return error_t::OK;
        }
        ::close(fd);
    }
    ::freeaddrinfo(res);
    return result;
}

::lhal::v2::error::error_t BsdTcpStream::attach(int fd, bool take_ownership)
{
    close();
    if (fd < 0) {
        return error_t::INVALID_ARGUMENT;
    }
    auto configured = configureSocket(fd);
    if (configured != error_t::OK) {
        if (take_ownership) {
            ::close(fd);
        }
        return configured;
    }
    _fd      = fd;
    _owns_fd = take_ownership;
    return error_t::OK;
}

void BsdTcpStream::close()
{
    if (_owns_fd && _fd >= 0) {
        ::close(_fd);
    }
    _fd      = -1;
    _owns_fd = false;
}

::lhal::v2::result_t<size_t> BsdTcpStream::read(data::DataSpan dst)
{
    if (_fd < 0) {
        return lhal::v2::make_unexpected(error_t::CLOSED);
    }
    if (dst.data == nullptr || dst.size == 0) {
        return static_cast<size_t>(0);
    }
    // Poll the non-blocking socket up to the first-byte deadline (no
    // select(); rationale at sleepPollTick).
    const uint64_t deadline = monotonicMs() + read_timeout_ms;
    for (;;) {
        ssize_t n = ::recv(_fd, dst.data, dst.size, kRecvFlags);
        if (n > 0) {
            return static_cast<size_t>(n);
        }
        if (n == 0) {
            // Orderly peer shutdown — a state a serial line can never
            // report. Latch it: every later call answers CLOSED too.
            close();
            return lhal::v2::make_unexpected(error_t::CLOSED);
        }
        if (errno == EINTR) {
            continue;
        }
        if (errno != EAGAIN && errno != EWOULDBLOCK) {
            close();
            return lhal::v2::make_unexpected(error_t::IO_ERROR);
        }
        if (monotonicMs() >= deadline) {
            return static_cast<size_t>(0);  // nothing arrived in time
        }
        sleepPollTick();
    }
}

::lhal::v2::result_t<size_t> BsdTcpStream::readableBytes(void)
{
    if (_fd < 0) {
        return lhal::v2::make_unexpected(error_t::CLOSED);
    }
    int avail = 0;
    if (::ioctl(_fd, FIONREAD, &avail) != 0 || avail < 0) {
        return static_cast<size_t>(0);
    }
    return static_cast<size_t>(avail);
}

::lhal::v2::result_t<size_t> BsdTcpStream::write(data::ConstDataSpan src)
{
    _last_write_accepted = 0;
    if (_fd < 0) {
        return lhal::v2::make_unexpected(error_t::CLOSED);
    }
    size_t done             = 0;
    const uint64_t deadline = monotonicMs() + write_timeout_ms;
    while (done < src.size) {
        ssize_t n = ::send(_fd, src.data + done, src.size - done, kSendFlags);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                // Poll for send-buffer space (no select(); rationale at
                // sleepPollTick).
                if (monotonicMs() >= deadline) {
                    break;  // write timeout: report the short write
                }
                sleepPollTick();
                continue;
            }
            if (errno == EPIPE || errno == ECONNRESET) {
                _last_write_accepted = done;
                close();
                return lhal::v2::make_unexpected(error_t::CLOSED);
            }
            _last_write_accepted = done;
            return lhal::v2::make_unexpected(error_t::IO_ERROR);
        }
        done += static_cast<size_t>(n);
        _last_write_accepted = done;
    }
    return done;
}

::lhal::v2::error::error_t BsdTcpListener::listen(uint16_t port, const char* bind_addr, int backlog)
{
    close();
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        return error_t::IO_ERROR;
    }
    int one = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    struct sockaddr_in addr = {};
    addr.sin_family         = AF_INET;
    addr.sin_port           = htons(port);
    addr.sin_addr.s_addr    = htonl(INADDR_ANY);
    if (bind_addr != nullptr && ::inet_pton(AF_INET, bind_addr, &addr.sin_addr) != 1) {
        ::close(fd);
        return error_t::INVALID_ARGUMENT;
    }
    if (::bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0 || ::listen(fd, backlog) != 0) {
        ::close(fd);
        return error_t::IO_ERROR;
    }
    // Resolve a port-0 (ephemeral) request to the actual port.
    struct sockaddr_in bound = {};
    socklen_t len            = sizeof(bound);
    if (::getsockname(fd, reinterpret_cast<struct sockaddr*>(&bound), &len) != 0) {
        ::close(fd);
        return error_t::IO_ERROR;
    }
    // Non-blocking so accept() can be paced by select() alone.
    int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags >= 0) {
        (void)::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }
    _fd   = fd;
    _port = ntohs(bound.sin_port);
    return error_t::OK;
}

int BsdTcpListener::accept(uint32_t timeout_ms)
{
    if (_fd < 0) {
        return -1;
    }
    if (waitFd(_fd, false, timeout_ms) <= 0) {
        return -1;
    }
    int fd;
    do {
        fd = ::accept(_fd, nullptr, nullptr);
    } while (fd < 0 && errno == EINTR);
    return fd;
}

void BsdTcpListener::close()
{
    if (_fd >= 0) {
        ::close(_fd);
    }
    _fd   = -1;
    _port = 0;
}

}  // namespace lhal::v2::detail

#endif  // LHAL_DETAIL_BSD_TCP_AVAILABLE

#endif
