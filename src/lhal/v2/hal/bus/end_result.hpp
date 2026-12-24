// SPDX-License-Identifier: MIT
#ifndef LHAL_HAL_V2_BUS_END_RESULT_HPP
#define LHAL_HAL_V2_BUS_END_RESULT_HPP

#include "../error.hpp"
#include <string>

namespace lhal::v2::bus {

/*! @brief Outcome of the termination or recovery steps owned by this call. */
enum class EndState : uint8_t {
    NotRun,    ///< This call owns no termination, or rejected before taking responsibility.
    Released,  ///< The backend reports that this call completed its termination steps.
    Unknown,   ///< The backend did not report termination, or cannot separate its result.
    Stuck,     ///< A termination or recovery step failed or left the resource retained.
};

namespace detail {
constexpr EndState consistentEnding(EndState ending, error::error_t ending_error)
{
    return ending_error != error::error_t::OK && (ending == EndState::Released || ending == EndState::NotRun)
               ? EndState::Stuck
               : ending;
}
}  // namespace detail

namespace detail {
std::string endResultString(error::error_t operation, EndState ending, error::error_t ending_error);
}

/*! @brief Result of the completion and termination steps owned by one call.

    Part of the public API: the slave accessors' `stopListening(bus::Wait)`
    returns it to the application.

    A master's ownership-only close may report NotRun when each transfer already
    terminated its wire transaction. Stopping a future slave's reception reports
    Released after reception has stopped. Neither promises future bus health or
    success of every earlier frame; memory quiescence is a separate contract.
 */
class [[nodiscard]] EndResult {
public:
    /*! @brief Report that this call completed its termination steps. */
    static constexpr EndResult released()
    {
        return EndResult{error::error_t::OK, EndState::Released, error::error_t::OK};
    }
    /*! @brief Report that this call owns no termination steps. */
    static constexpr EndResult notRun()
    {
        return EndResult{error::error_t::OK, EndState::NotRun, error::error_t::OK};
    }
    /*! @brief Report an unreported or inseparable termination outcome. */
    static constexpr EndResult unknown()
    {
        return EndResult{error::error_t::OK, EndState::Unknown, error::error_t::OK};
    }
    /*! @brief Report a failure with an explicitly chosen termination outcome. */
    static constexpr EndResult failure(error::error_t operation, EndState ending,
                                       error::error_t ending_error = error::error_t::OK)
    {
        return EndResult{operation, ending, ending_error};
    }
    /*! @brief Return prerequisite or outstanding I/O results owned by this call. */
    constexpr error::error_t operation() const
    {
        return _operation;
    }
    /*! @brief Return the termination or recovery outcome owned by this call. */
    constexpr EndState ending() const
    {
        return _ending;
    }
    /*! @brief Return the explicitly reported termination error. */
    constexpr error::error_t endingError() const
    {
        return _ending_error;
    }
    /*! @brief Return whether this call fulfilled its own completion responsibilities. */
    constexpr bool completed() const
    {
        return _operation == error::error_t::OK && (_ending == EndState::Released || _ending == EndState::NotRun);
    }
    /*! @brief Return both outcome axes and the termination error for diagnostics. */
    std::string toString() const
    {
        return detail::endResultString(_operation, _ending, _ending_error);
    }

private:
    constexpr EndResult(error::error_t operation, EndState ending, error::error_t ending_error)
        : _operation{operation}, _ending{detail::consistentEnding(ending, ending_error)}, _ending_error{ending_error}
    {
    }
    error::error_t _operation;
    EndState _ending;
    error::error_t _ending_error;
};

namespace detail {
inline error::error_t accessFailureCode(error::error_t status)
{
    // Failed public Access operations must report a negative error code.
    return error::isError(status) ? status : error::error_t::UNKNOWN_ERROR;
}
inline result_t<void> accessEndResult(const EndResult& ended)
{
    if (ended.operation() != error::error_t::OK) {
        return lhal::v2::make_unexpected(accessFailureCode(ended.operation()));
    }
    if (error::isError(ended.endingError())) {
        return lhal::v2::make_unexpected(ended.endingError());
    }
    // Some backends place an unfinished positive close status on this axis.
    if (ended.endingError() != error::error_t::OK) {
        return lhal::v2::make_unexpected(error::error_t::UNKNOWN_ERROR);
    }
    if (ended.ending() == EndState::Stuck) {
        return lhal::v2::make_unexpected(error::error_t::UNKNOWN_ERROR);
    }
    // Public Access completion promises a definite outcome: backends verify or
    // recover termination to Released/NotRun/Stuck wherever line or driver
    // state is observable. An unreported Unknown without a failure code (e.g.
    // minimal test stubs) is accepted here.
    return {};
}
inline result_t<void> accessEndResult(const result_t<void>& ended)
{
    if (!ended.has_value()) return lhal::v2::make_unexpected(accessFailureCode(ended.error()));
    return {};
}

// The sole primitive error priority shared by transfer and protocol boundaries.
constexpr error::error_t resultError(error::error_t operation, EndState ending, error::error_t ending_error)
{
    if (operation != error::error_t::OK) {
        return operation;
    }
    if (error::isError(ending_error)) {
        return ending_error;
    }
    if (ending == EndState::Unknown || ending == EndState::Stuck) {
        return error::error_t::UNKNOWN_ERROR;
    }
    return error::error_t::OK;
}
struct ResultParts {
    error::error_t operation;
    EndState ending;
    error::error_t ending_error;
    bool second_ending;
};
// Enum order is severity order. A tie keeps the first explicit termination error.
constexpr ResultParts mergeResultParts(error::error_t first_operation, EndState first_ending,
                                       error::error_t first_error, error::error_t second_operation,
                                       EndState second_ending, error::error_t second_error)
{
    const bool second = static_cast<uint8_t>(second_ending) > static_cast<uint8_t>(first_ending) ||
                        (second_ending == first_ending && !error::isError(first_error) && error::isError(second_error));
    const auto selected_error = second ? second_error : first_error;
    const auto other_error    = second ? first_error : second_error;
    const auto ending_error   = (!error::isError(selected_error) || selected_error == error::error_t::UNKNOWN_ERROR) &&
                                      error::isError(other_error)
                                    ? other_error
                                    : selected_error;
    return {first_operation != error::error_t::OK ? first_operation : second_operation,
            second ? second_ending : first_ending, ending_error, second};
}
// Construct only from explicitly observed primitive outcomes, never result_t.
constexpr EndResult observedEnd(error::error_t operation, EndState ending, error::error_t ending_error)
{
    if (operation == error::error_t::OK && ending_error == error::error_t::OK) {
        if (ending == EndState::Released) {
            return EndResult::released();
        }
        if (ending == EndState::NotRun) {
            return EndResult::notRun();
        }
        if (ending == EndState::Unknown) {
            return EndResult::unknown();
        }
    }
    return EndResult::failure(operation, ending, ending_error);
}
// End callbacks start with Unknown. Only an explicit backend Stuck report
// identifies its one-axis error as termination rather than outstanding I/O.
constexpr EndResult observedEndOperation(error::error_t operation, EndState ending, error::error_t ending_error)
{
    if (ending == EndState::Stuck && error::isError(ending_error) && operation == ending_error) {
        operation = error::error_t::OK;
    }
    return observedEnd(operation, ending, ending_error);
}
constexpr EndResult combineEndResults(const EndResult& first, const EndResult& second)
{
    const auto merged = mergeResultParts(first.operation(), first.ending(), first.endingError(), second.operation(),
                                         second.ending(), second.endingError());
    return observedEnd(merged.operation, merged.ending, merged.ending_error);
}
}  // namespace detail
}  // namespace lhal::v2::bus
#endif
