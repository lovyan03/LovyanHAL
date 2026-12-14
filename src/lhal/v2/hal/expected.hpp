// SPDX-License-Identifier: MIT
#ifndef LHAL_V2_HAL_EXPECTED_HPP_
#define LHAL_V2_HAL_EXPECTED_HPP_

#include <cstdlib>
#include <initializer_list>
#include <memory>
#include <new>
#include <type_traits>
#include <utility>

namespace lhal::v2 {

using std::in_place;
using std::in_place_t;

struct unexpect_t {
    explicit unexpect_t() = default;
};
inline constexpr unexpect_t unexpect{};

template <class E>
class unexpected {
public:
    static_assert(!std::is_same<E, void>::value, "unexpected<void> is ill-formed");
    static_assert(!std::is_reference<E>::value, "unexpected<E&> is ill-formed");

    constexpr unexpected(const unexpected&)            = default;
    constexpr unexpected(unexpected&&)                 = default;
    constexpr unexpected& operator=(const unexpected&) = default;
    constexpr unexpected& operator=(unexpected&&)      = default;
    ~unexpected()                                      = default;

    template <class Err = E, std::enable_if_t<!std::is_same<std::decay_t<Err>, unexpected>::value &&
                                                  !std::is_same<std::decay_t<Err>, in_place_t>::value &&
                                                  std::is_constructible<E, Err>::value,
                                              int> = 0>
    constexpr explicit unexpected(Err&& e) noexcept(std::is_nothrow_constructible<E, Err>::value)
        : _val(std::forward<Err>(e))
    {
    }

    template <class... Args, std::enable_if_t<std::is_constructible<E, Args...>::value, int> = 0>
    constexpr explicit unexpected(in_place_t, Args&&... args) noexcept(std::is_nothrow_constructible<E, Args...>::value)
        : _val(std::forward<Args>(args)...)
    {
    }

    constexpr const E& value() const& noexcept
    {
        return _val;
    }
    constexpr E& value() & noexcept
    {
        return _val;
    }
    constexpr const E&& value() const&& noexcept
    {
        return std::move(_val);
    }
    constexpr E&& value() && noexcept
    {
        return std::move(_val);
    }

    constexpr const E& error() const& noexcept
    {
        return _val;
    }
    constexpr E& error() & noexcept
    {
        return _val;
    }
    constexpr const E&& error() const&& noexcept
    {
        return std::move(_val);
    }
    constexpr E&& error() && noexcept
    {
        return std::move(_val);
    }

private:
    E _val;
};

template <class E1, class E2>
constexpr bool operator==(const unexpected<E1>& lhs, const unexpected<E2>& rhs)
{
    return lhs.value() == rhs.value();
}

template <class E1, class E2>
constexpr bool operator!=(const unexpected<E1>& lhs, const unexpected<E2>& rhs)
{
    return !(lhs == rhs);
}

template <class E>
constexpr unexpected<std::decay_t<E>> make_unexpected(E&& e)
{
    return unexpected<std::decay_t<E>>(std::forward<E>(e));
}

template <class T, class E>
class expected;

namespace detail {

template <class T>
struct is_expected_impl : std::false_type {};

template <class T, class E>
struct is_expected_impl<expected<T, E>> : std::true_type {};

template <class T>
struct is_unexpected_impl : std::false_type {};

template <class E>
struct is_unexpected_impl<unexpected<E>> : std::true_type {};

template <class T, class E, bool = std::is_trivially_destructible<T>::value && std::is_trivially_destructible<E>::value>
struct expected_storage {
    union {
        T _val;
        E _err;
    };
    bool _has_val;

    constexpr expected_storage() noexcept(std::is_nothrow_default_constructible<T>::value) : _val(), _has_val(true)
    {
    }

    struct uninit_tag {};
    constexpr explicit expected_storage(uninit_tag) noexcept : _has_val(false)
    {
    }

    template <class... Args>
    constexpr explicit expected_storage(in_place_t,
                                        Args&&... args) noexcept(std::is_nothrow_constructible<T, Args...>::value)
        : _val(std::forward<Args>(args)...), _has_val(true)
    {
    }

    template <class... Args>
    constexpr explicit expected_storage(unexpect_t,
                                        Args&&... args) noexcept(std::is_nothrow_constructible<E, Args...>::value)
        : _err(std::forward<Args>(args)...), _has_val(false)
    {
    }

    ~expected_storage() = default;
};

template <class T, class E>
struct expected_storage<T, E, false> {
    union {
        T _val;
        E _err;
    };
    bool _has_val;

    constexpr expected_storage() noexcept(std::is_nothrow_default_constructible<T>::value) : _val(), _has_val(true)
    {
    }

    struct uninit_tag {};
    constexpr explicit expected_storage(uninit_tag) noexcept : _has_val(false)
    {
    }

    template <class... Args>
    constexpr explicit expected_storage(in_place_t,
                                        Args&&... args) noexcept(std::is_nothrow_constructible<T, Args...>::value)
        : _val(std::forward<Args>(args)...), _has_val(true)
    {
    }

    template <class... Args>
    constexpr explicit expected_storage(unexpect_t,
                                        Args&&... args) noexcept(std::is_nothrow_constructible<E, Args...>::value)
        : _err(std::forward<Args>(args)...), _has_val(false)
    {
    }

    ~expected_storage()
    {
        if (_has_val) {
            _val.~T();
        } else {
            _err.~E();
        }
    }
};

template <class E, bool = std::is_trivially_destructible<E>::value>
struct expected_void_storage {
    union {
        unsigned char _dummy;
        E _err;
    };
    bool _has_val;

    constexpr expected_void_storage() noexcept : _dummy(0), _has_val(true)
    {
    }

    template <class... Args>
    constexpr explicit expected_void_storage(unexpect_t,
                                             Args&&... args) noexcept(std::is_nothrow_constructible<E, Args...>::value)
        : _err(std::forward<Args>(args)...), _has_val(false)
    {
    }

    ~expected_void_storage() = default;
};

template <class E>
struct expected_void_storage<E, false> {
    union {
        unsigned char _dummy;
        E _err;
    };
    bool _has_val;

    constexpr expected_void_storage() noexcept : _dummy(0), _has_val(true)
    {
    }

    template <class... Args>
    constexpr explicit expected_void_storage(unexpect_t,
                                             Args&&... args) noexcept(std::is_nothrow_constructible<E, Args...>::value)
        : _err(std::forward<Args>(args)...), _has_val(false)
    {
    }

    ~expected_void_storage()
    {
        if (!_has_val) {
            _err.~E();
        }
    }
};

template <class T, class E>
struct expected_ops : expected_storage<T, E> {
    using base = expected_storage<T, E>;
    using base::base;

    void destroy_val() noexcept
    {
        if constexpr (!std::is_trivially_destructible<T>::value) {
            this->_val.~T();
        }
    }
    void destroy_err() noexcept
    {
        if constexpr (!std::is_trivially_destructible<E>::value) {
            this->_err.~E();
        }
    }

    template <class... Args>
    void construct_val(Args&&... args) noexcept(std::is_nothrow_constructible<T, Args...>::value)
    {
        ::new (static_cast<void*>(std::addressof(this->_val))) T(std::forward<Args>(args)...);
        this->_has_val = true;
    }

    template <class... Args>
    void construct_err(Args&&... args) noexcept(std::is_nothrow_constructible<E, Args...>::value)
    {
        ::new (static_cast<void*>(std::addressof(this->_err))) E(std::forward<Args>(args)...);
        this->_has_val = false;
    }

    void construct_from(const expected_ops& rhs)
    {
        if (rhs._has_val) {
            construct_val(rhs._val);
        } else {
            construct_err(rhs._err);
        }
    }

    void construct_from(expected_ops&& rhs) noexcept(std::is_nothrow_move_constructible<T>::value &&
                                                     std::is_nothrow_move_constructible<E>::value)
    {
        if (rhs._has_val) {
            construct_val(std::move(rhs._val));
        } else {
            construct_err(std::move(rhs._err));
        }
    }

    void assign_from(const expected_ops& rhs)
    {
        if (this->_has_val && rhs._has_val) {
            this->_val = rhs._val;
        } else if (!this->_has_val && !rhs._has_val) {
            this->_err = rhs._err;
        } else if (this->_has_val && !rhs._has_val) {
            destroy_val();
            construct_err(rhs._err);
        } else {
            destroy_err();
            construct_val(rhs._val);
        }
    }

    void assign_from(expected_ops&& rhs) noexcept(std::is_nothrow_move_assignable<T>::value &&
                                                  std::is_nothrow_move_constructible<T>::value &&
                                                  std::is_nothrow_move_assignable<E>::value &&
                                                  std::is_nothrow_move_constructible<E>::value)
    {
        if (this->_has_val && rhs._has_val) {
            this->_val = std::move(rhs._val);
        } else if (!this->_has_val && !rhs._has_val) {
            this->_err = std::move(rhs._err);
        } else if (this->_has_val && !rhs._has_val) {
            destroy_val();
            construct_err(std::move(rhs._err));
        } else {
            destroy_err();
            construct_val(std::move(rhs._val));
        }
    }
};

template <class T, class E, bool = std::is_copy_constructible<T>::value && std::is_copy_constructible<E>::value>
struct expected_copy_base : expected_ops<T, E> {
    using base = expected_ops<T, E>;
    using base::base;
    expected_copy_base() = default;
    expected_copy_base(const expected_copy_base& rhs) : base(typename base::uninit_tag{})
    {
        this->construct_from(rhs);
    }
    expected_copy_base(expected_copy_base&&)                 = default;
    expected_copy_base& operator=(const expected_copy_base&) = default;
    expected_copy_base& operator=(expected_copy_base&&)      = default;
};

template <class T, class E>
struct expected_copy_base<T, E, false> : expected_ops<T, E> {
    using base = expected_ops<T, E>;
    using base::base;
    expected_copy_base()                                     = default;
    expected_copy_base(const expected_copy_base&)            = delete;
    expected_copy_base(expected_copy_base&&)                 = default;
    expected_copy_base& operator=(const expected_copy_base&) = default;
    expected_copy_base& operator=(expected_copy_base&&)      = default;
};

template <class T, class E, bool = std::is_move_constructible<T>::value && std::is_move_constructible<E>::value>
struct expected_move_base : expected_copy_base<T, E> {
    using base = expected_copy_base<T, E>;
    using base::base;
    expected_move_base()                          = default;
    expected_move_base(const expected_move_base&) = default;
    expected_move_base(expected_move_base&& rhs) noexcept(std::is_nothrow_move_constructible<T>::value &&
                                                          std::is_nothrow_move_constructible<E>::value)
        : base(typename base::uninit_tag{})
    {
        this->construct_from(std::move(rhs));
    }
    expected_move_base& operator=(const expected_move_base&) = default;
    expected_move_base& operator=(expected_move_base&&)      = default;
};

template <class T, class E>
struct expected_move_base<T, E, false> : expected_copy_base<T, E> {
    using base = expected_copy_base<T, E>;
    using base::base;
    expected_move_base()                                     = default;
    expected_move_base(const expected_move_base&)            = default;
    expected_move_base(expected_move_base&&)                 = delete;
    expected_move_base& operator=(const expected_move_base&) = default;
    expected_move_base& operator=(expected_move_base&&)      = default;
};

template <class T, class E,
          bool = std::is_copy_constructible<T>::value && std::is_copy_assignable<T>::value &&
                 std::is_copy_constructible<E>::value && std::is_copy_assignable<E>::value>
struct expected_copy_assign_base : expected_move_base<T, E> {
    using base = expected_move_base<T, E>;
    using base::base;
    expected_copy_assign_base()                                 = default;
    expected_copy_assign_base(const expected_copy_assign_base&) = default;
    expected_copy_assign_base(expected_copy_assign_base&&)      = default;
    expected_copy_assign_base& operator=(const expected_copy_assign_base& rhs)
    {
        if (this != &rhs) {
            this->assign_from(rhs);
        }
        return *this;
    }
    expected_copy_assign_base& operator=(expected_copy_assign_base&&) = default;
};

template <class T, class E>
struct expected_copy_assign_base<T, E, false> : expected_move_base<T, E> {
    using base = expected_move_base<T, E>;
    using base::base;
    expected_copy_assign_base()                                            = default;
    expected_copy_assign_base(const expected_copy_assign_base&)            = default;
    expected_copy_assign_base(expected_copy_assign_base&&)                 = default;
    expected_copy_assign_base& operator=(const expected_copy_assign_base&) = delete;
    expected_copy_assign_base& operator=(expected_copy_assign_base&&)      = default;
};

template <class T, class E,
          bool = std::is_move_constructible<T>::value && std::is_move_assignable<T>::value &&
                 std::is_move_constructible<E>::value && std::is_move_assignable<E>::value>
struct expected_move_assign_base : expected_copy_assign_base<T, E> {
    using base = expected_copy_assign_base<T, E>;
    using base::base;
    expected_move_assign_base()                                            = default;
    expected_move_assign_base(const expected_move_assign_base&)            = default;
    expected_move_assign_base(expected_move_assign_base&&)                 = default;
    expected_move_assign_base& operator=(const expected_move_assign_base&) = default;
    expected_move_assign_base& operator=(expected_move_assign_base&& rhs) noexcept(
        std::is_nothrow_move_assignable<T>::value && std::is_nothrow_move_constructible<T>::value &&
        std::is_nothrow_move_assignable<E>::value && std::is_nothrow_move_constructible<E>::value)
    {
        if (this != &rhs) {
            this->assign_from(std::move(rhs));
        }
        return *this;
    }
};

template <class T, class E>
struct expected_move_assign_base<T, E, false> : expected_copy_assign_base<T, E> {
    using base = expected_copy_assign_base<T, E>;
    using base::base;
    expected_move_assign_base()                                            = default;
    expected_move_assign_base(const expected_move_assign_base&)            = default;
    expected_move_assign_base(expected_move_assign_base&&)                 = default;
    expected_move_assign_base& operator=(const expected_move_assign_base&) = default;
    expected_move_assign_base& operator=(expected_move_assign_base&&)      = delete;
};

struct default_ctor_tag {};

template <bool Enable>
struct enable_default_ctor {
    constexpr enable_default_ctor() noexcept = default;
    constexpr explicit enable_default_ctor(default_ctor_tag) noexcept
    {
    }
};

template <>
struct enable_default_ctor<false> {
    enable_default_ctor() = delete;
    constexpr explicit enable_default_ctor(default_ctor_tag) noexcept
    {
    }
    constexpr enable_default_ctor(const enable_default_ctor&)  = default;
    constexpr enable_default_ctor(enable_default_ctor&&)       = default;
    enable_default_ctor& operator=(const enable_default_ctor&) = default;
    enable_default_ctor& operator=(enable_default_ctor&&)      = default;
};

}  // namespace detail

template <class T, class E>
class expected : private detail::expected_move_assign_base<T, E>,
                 private detail::enable_default_ctor<std::is_default_constructible<T>::value> {
    static_assert(!std::is_reference<T>::value, "expected<T&, E> is ill-formed");
    static_assert(!std::is_same<std::remove_cv_t<T>, in_place_t>::value, "expected<in_place_t, E> is ill-formed");
    static_assert(!std::is_same<std::remove_cv_t<T>, unexpect_t>::value, "expected<unexpect_t, E> is ill-formed");
    static_assert(!detail::is_unexpected_impl<std::remove_cv_t<T>>::value,
                  "expected<unexpected<...>, E> is ill-formed");

    using base      = detail::expected_move_assign_base<T, E>;
    using dtor_base = detail::enable_default_ctor<std::is_default_constructible<T>::value>;

public:
    using value_type      = T;
    using error_type      = E;
    using unexpected_type = unexpected<E>;

    constexpr expected()                 = default;
    expected(const expected&)            = default;
    expected(expected&&)                 = default;
    expected& operator=(const expected&) = default;
    expected& operator=(expected&&)      = default;
    ~expected()                          = default;

    template <class... Args, std::enable_if_t<std::is_constructible<T, Args...>::value, int> = 0>
    constexpr explicit expected(in_place_t, Args&&... args) noexcept(std::is_nothrow_constructible<T, Args...>::value)
        : base(in_place, std::forward<Args>(args)...), dtor_base(detail::default_ctor_tag{})
    {
    }

    template <class U, class... Args,
              std::enable_if_t<std::is_constructible<T, std::initializer_list<U>&, Args...>::value, int> = 0>
    constexpr explicit expected(in_place_t, std::initializer_list<U> il, Args&&... args) noexcept(
        std::is_nothrow_constructible<T, std::initializer_list<U>&, Args...>::value)
        : base(in_place, il, std::forward<Args>(args)...), dtor_base(detail::default_ctor_tag{})
    {
    }

    template <class... Args, std::enable_if_t<std::is_constructible<E, Args...>::value, int> = 0>
    constexpr explicit expected(unexpect_t, Args&&... args) noexcept(std::is_nothrow_constructible<E, Args...>::value)
        : base(unexpect, std::forward<Args>(args)...), dtor_base(detail::default_ctor_tag{})
    {
    }

    template <
        class G                                                                                                     = E,
        std::enable_if_t<std::is_constructible<E, const G&>::value && std::is_convertible<const G&, E>::value, int> = 0>
    constexpr expected(const unexpected<G>& e) noexcept(std::is_nothrow_constructible<E, const G&>::value)
        : base(unexpect, e.value()), dtor_base(detail::default_ctor_tag{})
    {
    }

    template <class G               = E,
              std::enable_if_t<std::is_constructible<E, const G&>::value && !std::is_convertible<const G&, E>::value,
                               int> = 0>
    constexpr explicit expected(const unexpected<G>& e) noexcept(std::is_nothrow_constructible<E, const G&>::value)
        : base(unexpect, e.value()), dtor_base(detail::default_ctor_tag{})
    {
    }

    template <class G                                                                                           = E,
              std::enable_if_t<std::is_constructible<E, G&&>::value && std::is_convertible<G&&, E>::value, int> = 0>
    constexpr expected(unexpected<G>&& e) noexcept(std::is_nothrow_constructible<E, G&&>::value)
        : base(unexpect, std::move(e.value())), dtor_base(detail::default_ctor_tag{})
    {
    }

    template <class G                                                                                            = E,
              std::enable_if_t<std::is_constructible<E, G&&>::value && !std::is_convertible<G&&, E>::value, int> = 0>
    constexpr explicit expected(unexpected<G>&& e) noexcept(std::is_nothrow_constructible<E, G&&>::value)
        : base(unexpect, std::move(e.value())), dtor_base(detail::default_ctor_tag{})
    {
    }

    template <class U               = T,
              std::enable_if_t<!std::is_same<std::decay_t<U>, expected>::value &&
                                   !std::is_same<std::decay_t<U>, in_place_t>::value &&
                                   !std::is_same<std::decay_t<U>, unexpect_t>::value &&
                                   !detail::is_unexpected_impl<std::decay_t<U>>::value &&
                                   std::is_constructible<T, U&&>::value && std::is_convertible<U&&, T>::value,
                               int> = 0>
    constexpr expected(U&& v) noexcept(std::is_nothrow_constructible<T, U&&>::value)
        : base(in_place, std::forward<U>(v)), dtor_base(detail::default_ctor_tag{})
    {
    }

    template <class U               = T,
              std::enable_if_t<!std::is_same<std::decay_t<U>, expected>::value &&
                                   !std::is_same<std::decay_t<U>, in_place_t>::value &&
                                   !std::is_same<std::decay_t<U>, unexpect_t>::value &&
                                   !detail::is_unexpected_impl<std::decay_t<U>>::value &&
                                   std::is_constructible<T, U&&>::value && !std::is_convertible<U&&, T>::value,
                               int> = 0>
    constexpr explicit expected(U&& v) noexcept(std::is_nothrow_constructible<T, U&&>::value)
        : base(in_place, std::forward<U>(v)), dtor_base(detail::default_ctor_tag{})
    {
    }

    template <class U = T, std::enable_if_t<!std::is_same<std::decay_t<U>, expected>::value &&
                                                !detail::is_unexpected_impl<std::decay_t<U>>::value &&
                                                std::is_constructible<T, U>::value && std::is_assignable<T&, U>::value,
                                            int> = 0>
    expected& operator=(U&& v)
    {
        if (this->_has_val) {
            this->_val = std::forward<U>(v);
        } else {
            this->destroy_err();
            this->construct_val(std::forward<U>(v));
        }
        return *this;
    }

    template <
        class G                                                                                                     = E,
        std::enable_if_t<std::is_constructible<E, const G&>::value && std::is_assignable<E&, const G&>::value, int> = 0>
    expected& operator=(const unexpected<G>& e)
    {
        if (this->_has_val) {
            this->destroy_val();
            this->construct_err(e.value());
        } else {
            this->_err = e.value();
        }
        return *this;
    }

    template <class G                                                                                           = E,
              std::enable_if_t<std::is_constructible<E, G&&>::value && std::is_assignable<E&, G&&>::value, int> = 0>
    expected& operator=(unexpected<G>&& e)
    {
        if (this->_has_val) {
            this->destroy_val();
            this->construct_err(std::move(e.value()));
        } else {
            this->_err = std::move(e.value());
        }
        return *this;
    }

    template <class... Args, std::enable_if_t<std::is_constructible<T, Args...>::value, int> = 0>
    T& emplace(Args&&... args)
    {
        if (this->_has_val) {
            this->destroy_val();
        } else {
            this->destroy_err();
        }
        this->construct_val(std::forward<Args>(args)...);
        return this->_val;
    }

    constexpr bool has_value() const noexcept
    {
        return this->_has_val;
    }
    constexpr explicit operator bool() const noexcept
    {
        return this->_has_val;
    }

    constexpr T* operator->() noexcept
    {
        return std::addressof(this->_val);
    }
    constexpr const T* operator->() const noexcept
    {
        return std::addressof(this->_val);
    }
    constexpr T& operator*() & noexcept
    {
        return this->_val;
    }
    constexpr const T& operator*() const& noexcept
    {
        return this->_val;
    }
    constexpr T&& operator*() && noexcept
    {
        return std::move(this->_val);
    }
    constexpr const T&& operator*() const&& noexcept
    {
        return std::move(this->_val);
    }

    T& value() &
    {
        if (!this->_has_val) {
            std::abort();
        }
        return this->_val;
    }
    const T& value() const&
    {
        if (!this->_has_val) {
            std::abort();
        }
        return this->_val;
    }
    T&& value() &&
    {
        if (!this->_has_val) {
            std::abort();
        }
        return std::move(this->_val);
    }
    const T&& value() const&&
    {
        if (!this->_has_val) {
            std::abort();
        }
        return std::move(this->_val);
    }

    constexpr E& error() & noexcept
    {
        return this->_err;
    }
    constexpr const E& error() const& noexcept
    {
        return this->_err;
    }
    constexpr E&& error() && noexcept
    {
        return std::move(this->_err);
    }
    constexpr const E&& error() const&& noexcept
    {
        return std::move(this->_err);
    }

    template <class U>
    constexpr T value_or(U&& default_value) const&
    {
        return this->_has_val ? this->_val : static_cast<T>(std::forward<U>(default_value));
    }

    template <class U>
    constexpr T value_or(U&& default_value) &&
    {
        return this->_has_val ? std::move(this->_val) : static_cast<T>(std::forward<U>(default_value));
    }
};

template <class E>
class expected<void, E> : private detail::expected_void_storage<E> {
    using base = detail::expected_void_storage<E>;

    void destroy_err() noexcept
    {
        if constexpr (!std::is_trivially_destructible<E>::value) {
            this->_err.~E();
        }
    }

    template <class... Args>
    void construct_err(Args&&... args) noexcept(std::is_nothrow_constructible<E, Args...>::value)
    {
        ::new (static_cast<void*>(std::addressof(this->_err))) E(std::forward<Args>(args)...);
        this->_has_val = false;
    }

public:
    using value_type      = void;
    using error_type      = E;
    using unexpected_type = unexpected<E>;

    constexpr expected() noexcept : base()
    {
    }
    constexpr explicit expected(in_place_t) noexcept : base()
    {
    }

    template <class... Args, std::enable_if_t<std::is_constructible<E, Args...>::value, int> = 0>
    constexpr explicit expected(unexpect_t, Args&&... args) noexcept(std::is_nothrow_constructible<E, Args...>::value)
        : base(unexpect, std::forward<Args>(args)...)
    {
    }

    template <
        class G                                                                                                     = E,
        std::enable_if_t<std::is_constructible<E, const G&>::value && std::is_convertible<const G&, E>::value, int> = 0>
    constexpr expected(const unexpected<G>& e) noexcept(std::is_nothrow_constructible<E, const G&>::value)
        : base(unexpect, e.value())
    {
    }

    template <class G                                                                                           = E,
              std::enable_if_t<std::is_constructible<E, G&&>::value && std::is_convertible<G&&, E>::value, int> = 0>
    constexpr expected(unexpected<G>&& e) noexcept(std::is_nothrow_constructible<E, G&&>::value)
        : base(unexpect, std::move(e.value()))
    {
    }

    expected(const expected& rhs) : base()
    {
        if (!rhs._has_val) {
            construct_err(rhs._err);
        }
    }

    expected(expected&& rhs) noexcept(std::is_nothrow_move_constructible<E>::value) : base()
    {
        if (!rhs._has_val) {
            construct_err(std::move(rhs._err));
        }
    }

    expected& operator=(const expected& rhs)
    {
        if (this == &rhs) {
            return *this;
        }
        if (this->_has_val && !rhs._has_val) {
            construct_err(rhs._err);
        } else if (!this->_has_val && rhs._has_val) {
            destroy_err();
            this->_has_val = true;
        } else if (!this->_has_val && !rhs._has_val) {
            this->_err = rhs._err;
        }
        return *this;
    }

    expected& operator=(expected&& rhs) noexcept(std::is_nothrow_move_assignable<E>::value &&
                                                 std::is_nothrow_move_constructible<E>::value)
    {
        if (this == &rhs) {
            return *this;
        }
        if (this->_has_val && !rhs._has_val) {
            construct_err(std::move(rhs._err));
        } else if (!this->_has_val && rhs._has_val) {
            destroy_err();
            this->_has_val = true;
        } else if (!this->_has_val && !rhs._has_val) {
            this->_err = std::move(rhs._err);
        }
        return *this;
    }

    template <
        class G                                                                                                     = E,
        std::enable_if_t<std::is_constructible<E, const G&>::value && std::is_assignable<E&, const G&>::value, int> = 0>
    expected& operator=(const unexpected<G>& e)
    {
        if (this->_has_val) {
            construct_err(e.value());
        } else {
            this->_err = e.value();
        }
        return *this;
    }

    template <class G                                                                                           = E,
              std::enable_if_t<std::is_constructible<E, G&&>::value && std::is_assignable<E&, G&&>::value, int> = 0>
    expected& operator=(unexpected<G>&& e)
    {
        if (this->_has_val) {
            construct_err(std::move(e.value()));
        } else {
            this->_err = std::move(e.value());
        }
        return *this;
    }

    ~expected() = default;

    void emplace() noexcept
    {
        if (!this->_has_val) {
            destroy_err();
            this->_has_val = true;
        }
    }

    constexpr bool has_value() const noexcept
    {
        return this->_has_val;
    }
    constexpr explicit operator bool() const noexcept
    {
        return this->_has_val;
    }
    constexpr void operator*() const noexcept
    {
    }
    void value() const
    {
        if (!this->_has_val) {
            std::abort();
        }
    }

    constexpr E& error() & noexcept
    {
        return this->_err;
    }
    constexpr const E& error() const& noexcept
    {
        return this->_err;
    }
    constexpr E&& error() && noexcept
    {
        return std::move(this->_err);
    }
    constexpr const E&& error() const&& noexcept
    {
        return std::move(this->_err);
    }
};

template <class T1, class E1, class T2, class E2,
          std::enable_if_t<!std::is_void<T1>::value && !std::is_void<T2>::value, int> = 0>
constexpr bool operator==(const expected<T1, E1>& lhs, const expected<T2, E2>& rhs)
{
    return (lhs.has_value() != rhs.has_value()) ? false
                                                : (lhs.has_value() ? (*lhs == *rhs) : (lhs.error() == rhs.error()));
}

template <class E1, class E2>
constexpr bool operator==(const expected<void, E1>& lhs, const expected<void, E2>& rhs)
{
    return (lhs.has_value() != rhs.has_value()) ? false : (lhs.has_value() ? true : (lhs.error() == rhs.error()));
}

template <class T1, class E1, class T2, class E2>
constexpr bool operator!=(const expected<T1, E1>& lhs, const expected<T2, E2>& rhs)
{
    return !(lhs == rhs);
}

template <class T, class E, class U,
          std::enable_if_t<!std::is_void<T>::value && !detail::is_expected_impl<U>::value &&
                               !detail::is_unexpected_impl<U>::value,
                           int> = 0>
constexpr bool operator==(const expected<T, E>& lhs, const U& rhs)
{
    return lhs.has_value() && (*lhs == rhs);
}

template <class T, class E, class U,
          std::enable_if_t<!std::is_void<T>::value && !detail::is_expected_impl<U>::value &&
                               !detail::is_unexpected_impl<U>::value,
                           int> = 0>
constexpr bool operator==(const U& lhs, const expected<T, E>& rhs)
{
    return rhs.has_value() && (lhs == *rhs);
}

template <class T, class E, class U,
          std::enable_if_t<!std::is_void<T>::value && !detail::is_expected_impl<U>::value &&
                               !detail::is_unexpected_impl<U>::value,
                           int> = 0>
constexpr bool operator!=(const expected<T, E>& lhs, const U& rhs)
{
    return !(lhs == rhs);
}

template <class T, class E, class U,
          std::enable_if_t<!std::is_void<T>::value && !detail::is_expected_impl<U>::value &&
                               !detail::is_unexpected_impl<U>::value,
                           int> = 0>
constexpr bool operator!=(const U& lhs, const expected<T, E>& rhs)
{
    return !(lhs == rhs);
}

template <class T, class E, class G>
constexpr bool operator==(const expected<T, E>& lhs, const unexpected<G>& rhs)
{
    return !lhs.has_value() && (lhs.error() == rhs.value());
}

template <class T, class E, class G>
constexpr bool operator==(const unexpected<G>& lhs, const expected<T, E>& rhs)
{
    return !rhs.has_value() && (lhs.value() == rhs.error());
}

template <class T, class E, class G>
constexpr bool operator!=(const expected<T, E>& lhs, const unexpected<G>& rhs)
{
    return !(lhs == rhs);
}

template <class T, class E, class G>
constexpr bool operator!=(const unexpected<G>& lhs, const expected<T, E>& rhs)
{
    return !(lhs == rhs);
}

}  // namespace lhal::v2

#endif
