// SPDX-License-Identifier: MIT
#include "lhal/hal/v2/bus/transfer_result.hpp"

namespace lhal::v2::bus::detail {
std::string transferResultString(error::error_t operation, EndState ending, TransferStage stage,
                                 error::error_t ending_error)
{
    const char* stage_name = "Unknown";
    switch (stage) {
        case TransferStage::Unknown:
            break;
        case TransferStage::Lock:
            stage_name = "Lock";
            break;
        case TransferStage::Begin:
            stage_name = "Begin";
            break;
        case TransferStage::Address:
            stage_name = "Address";
            break;
        case TransferStage::Data:
            stage_name = "Data";
            break;
        case TransferStage::Terminate:
            stage_name = "Terminate";
            break;
        case TransferStage::Recover:
            stage_name = "Recover";
            break;
        case TransferStage::End:
            stage_name = "End";
            break;
    }
    return endResultString(operation, ending, ending_error) + " stage=" + stage_name;
}
}  // namespace lhal::v2::bus::detail
