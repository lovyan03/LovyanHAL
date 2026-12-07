// SPDX-License-Identifier: MIT
#include "lhal/hal/v2/bus/end_result.hpp"

namespace lhal::v2::bus::detail {
std::string endResultString(error::error_t operation, EndState ending, error::error_t ending_error)
{
    const char* end_name = "Unknown";
    switch (ending) {
        case EndState::NotRun:
            end_name = "NotRun";
            break;
        case EndState::Released:
            end_name = "Released";
            break;
        case EndState::Unknown:
            break;
        case EndState::Stuck:
            end_name = "Stuck";
            break;
    }
    return std::string{"operation="} + error::toString(operation) + " ending=" + end_name +
           " endingError=" + error::toString(ending_error);
}
}  // namespace lhal::v2::bus::detail
