// SPDX-License-Identifier: MIT
#ifndef LHAL_TEST_TRANSFER_RESULT_ASSERT_HPP
#define LHAL_TEST_TRANSFER_RESULT_ASSERT_HPP
#include <lhal/hal/v2/bus/transfer_result.hpp>

namespace m5hal_test_support {
inline bool resultCompleted(const lhal::v2::bus::EndResult& result)
{
    return result.completed();
}
inline auto resultError(const lhal::v2::bus::EndResult& result)
{
    return lhal::v2::bus::detail::resultError(result.operation(), result.ending(), result.endingError());
}

template <class T>
bool resultCompleted(const lhal::v2::result_t<T>& result)
{
    return result.has_value();
}
template <class T>
bool resultCompleted(const lhal::v2::bus::TransferResult<T>& result)
{
    return result.completed();
}
template <class T>
auto resultError(const lhal::v2::result_t<T>& result)
{
    if (result.has_value()) return lhal::v2::error::error_t::OK;
    return result.error();
}
template <class T>
auto resultError(const lhal::v2::bus::TransferResult<T>& result)
{
    return lhal::v2::bus::detail::foldTransferError(result);
}
template <class T>
const T& resultValue(const lhal::v2::result_t<T>& result)
{
    return result.value();
}
template <class T>
const T& resultValue(const lhal::v2::bus::TransferResult<T>& result)
{
    return *result.valueIfUsable();
}
template <class T>
auto resultOperation(const lhal::v2::result_t<T>& result)
{
    if (result.has_value()) return lhal::v2::error::error_t::OK;
    return result.error();
}
inline auto resultOperation(const lhal::v2::bus::EndResult& result)
{
    return result.operation();
}
template <class T>
auto resultOperation(const lhal::v2::bus::TransferResult<T>& result)
{
    return result.operation();
}
template <class T>
const T* resultValuePointer(const lhal::v2::result_t<T>& result)
{
    if (!result.has_value()) return nullptr;
    return &result.value();
}
template <class T>
const T* resultValuePointer(const lhal::v2::bus::TransferResult<T>& result)
{
    return result.valueIfUsable();
}
template <class T>
std::string resultDescription(const lhal::v2::result_t<T>& result)
{
    return lhal::v2::error::toString(resultOperation(result));
}
inline auto resultDescription(const lhal::v2::bus::EndResult& result)
{
    return result.toString();
}
template <class T>
auto resultDescription(const lhal::v2::bus::TransferResult<T>& result)
{
    return result.toString();
}
}  // namespace m5hal_test_support
#endif
