// SPDX-License-Identifier: MIT
#ifndef LHAL_HAL_V2_BUS_TRANSFER_RESULT_HPP
#define LHAL_HAL_V2_BUS_TRANSFER_RESULT_HPP

#include "../error.hpp"
#include "end_result.hpp"
#include <string>
#include <type_traits>
#include <utility>

namespace lhal::v2::bus {

/*! @brief Stage at which an operation failed. */
enum class TransferStage : uint8_t {
    Unknown,    ///< No failure stage was reported.
    Lock,       ///< Acquiring bus ownership.
    Begin,      ///< Establishing the access window.
    Address,    ///< Addressing the target.
    Data,       ///< Exchanging caller data.
    Terminate,  ///< Terminating the wire transaction.
    Recover,    ///< Recovering the bus.
    End,        ///< Closing the access window.
};

namespace detail {
std::string transferResultString(error::error_t operation, EndState ending, TransferStage stage,
                                 error::error_t ending_error);
}

/*! @brief Internal wire outcome containing data, termination and failure stage. */
template <class T>
class [[nodiscard]] TransferResult {
public:
    /*! @brief Name a successful data operation and its termination outcome. */
    static TransferResult success(T value, EndState ending, TransferStage stage = TransferStage::Unknown,
                                  error::error_t ending_error = error::error_t::OK)
    {
        return TransferResult{std::move(value), error::error_t::OK, ending, stage, ending_error};
    }
    /*! @brief Name an operation failure and its termination outcome. */
    static TransferResult failure(error::error_t operation, EndState ending = EndState::NotRun,
                                  TransferStage stage         = TransferStage::Unknown,
                                  error::error_t ending_error = error::error_t::OK)
    {
        return TransferResult{T{}, operation, ending, stage, ending_error};
    }
    /*! @brief Construct an operation failure before wire activity. */
    TransferResult(lhal::v2::unexpected<error::error_t> failure)
        : TransferResult{T{}, failure.value(), EndState::NotRun, TransferStage::Unknown, error::error_t::OK}
    {
    }
    /*! @brief Return whether this call fulfilled its data and termination responsibilities. */
    bool completed() const
    {
        return _operation == error::error_t::OK && (_ending == EndState::Released || _ending == EndState::NotRun);
    }
    /*! @brief Return a usable value even when termination failed; null on operation failure. */
    const T* valueIfUsable() const
    {
        return _operation == error::error_t::OK ? &_value : nullptr;
    }
    /*! @brief Return the data operation result owned by this call. */
    error::error_t operation() const
    {
        return _operation;
    }
    /*! @brief Return the termination or recovery outcome owned by this call. */
    EndState ending() const
    {
        return _ending;
    }
    /*! @brief Return the reported failure stage, or Unknown. */
    TransferStage stage() const
    {
        return _stage;
    }
    /*! @brief Return the backend's termination error for internal wire folding. */
    error::error_t endingError() const
    {
        return _end_error;
    }
    /*! @brief Return diagnostic names without changing either result axis. */
    std::string toString() const
    {
        return detail::transferResultString(_operation, _ending, _stage, _end_error);
    }

private:
    TransferResult(T value, error::error_t operation, EndState ending, TransferStage stage, error::error_t ending_error)
        : _value{std::move(value)},
          _operation{operation},
          _ending{detail::consistentEnding(ending, ending_error)},
          _stage{stage},
          _end_error{ending_error}
    {
    }
    T _value{};
    error::error_t _operation = error::error_t::OK;
    EndState _ending;
    TransferStage _stage;
    error::error_t _end_error;
};

/*! @brief Operation and termination result for an operation with no value. */
template <>
class [[nodiscard]] TransferResult<void> {
public:
    /*! @brief Name a successful data operation and its termination outcome. */
    static TransferResult success(EndState ending, TransferStage stage = TransferStage::Unknown,
                                  error::error_t ending_error = error::error_t::OK)
    {
        return TransferResult{error::error_t::OK, ending, stage, ending_error};
    }
    /*! @brief Name an operation failure and its termination outcome. */
    static TransferResult failure(error::error_t operation, EndState ending = EndState::NotRun,
                                  TransferStage stage         = TransferStage::Unknown,
                                  error::error_t ending_error = error::error_t::OK)
    {
        return TransferResult{operation, ending, stage, ending_error};
    }
    /*! @brief Construct an operation failure before wire activity. */
    TransferResult(lhal::v2::unexpected<error::error_t> failure)
        : TransferResult{failure.value(), EndState::NotRun, TransferStage::Unknown, error::error_t::OK}
    {
    }
    /*! @brief Return whether this call fulfilled its data and termination responsibilities. */
    bool completed() const
    {
        return _operation == error::error_t::OK && (_ending == EndState::Released || _ending == EndState::NotRun);
    }
    /*! @brief Return the data operation result owned by this call. */
    error::error_t operation() const
    {
        return _operation;
    }
    /*! @brief Return the termination or recovery outcome owned by this call. */
    EndState ending() const
    {
        return _ending;
    }
    /*! @brief Return the reported failure stage, or Unknown. */
    TransferStage stage() const
    {
        return _stage;
    }
    /*! @brief Return the explicit termination error for wire folding. */
    error::error_t endingError() const
    {
        return _end_error;
    }
    /*! @brief Return diagnostic names for both axes and the failure stage. */
    std::string toString() const
    {
        return detail::transferResultString(_operation, _ending, _stage, _end_error);
    }

private:
    TransferResult(error::error_t operation, EndState ending, TransferStage stage, error::error_t ending_error)
        : _operation{operation},
          _ending{detail::consistentEnding(ending, ending_error)},
          _stage{stage},
          _end_error{ending_error}
    {
    }
    error::error_t _operation;
    EndState _ending;
    TransferStage _stage;
    error::error_t _end_error;
};

namespace detail {
// Wire protocols preserve their one-byte error policy at this single boundary.
template <class T>
error::error_t foldTransferError(const TransferResult<T>& result)
{
    return resultError(result.operation(), result.ending(), result.endingError());
}
template <class T>
result_t<T> toResult(const TransferResult<T>& result)
{
    const auto error = foldTransferError(result);
    if (error != error::error_t::OK) {
        return lhal::v2::make_unexpected(error);
    }
    if constexpr (std::is_void<T>::value) {
        return {};
    } else {
        return *result.valueIfUsable();
    }
}
// Adapter used while a kind's transfer API still returns one operation axis.
template <class T>
TransferResult<T> asTransferResult(const result_t<T>& result)
{
    if (!result.has_value()) {
        return TransferResult<T>::failure(result.error());
    }
    if constexpr (std::is_void<T>::value) {
        return TransferResult<void>::success(EndState::NotRun);
    } else {
        return TransferResult<T>::success(result.value(), EndState::NotRun);
    }
}
// A later no-op end must never erase an earlier unknown or failed termination.
template <class T>
TransferResult<T> foldTransferResult(const TransferResult<T>& body, const EndResult& end)
{
    const auto merged  = mergeResultParts(body.operation(), body.ending(), body.endingError(), end.operation(),
                                          end.ending(), end.endingError());
    const bool body_ok = body.operation() == error::error_t::OK;
    const bool end_failed =
        end.operation() != error::error_t::OK ||
        (merged.second_ending &&
         (end.ending() == EndState::Unknown || end.ending() == EndState::Stuck || error::isError(end.endingError())));
    const auto stage = body_ok && end_failed ? TransferStage::End : body.stage();
    if (merged.operation != error::error_t::OK) {
        return TransferResult<T>::failure(merged.operation, merged.ending, stage, merged.ending_error);
    }
    if constexpr (std::is_void<T>::value) {
        return TransferResult<void>::success(merged.ending, stage, merged.ending_error);
    } else {
        return TransferResult<T>::success(*body.valueIfUsable(), merged.ending, stage, merged.ending_error);
    }
}
}  // namespace detail
}  // namespace lhal::v2::bus
#endif
