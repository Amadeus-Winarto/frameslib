#pragma once

#include <cmath>
#include <concepts>
#include <limits>
#include <numbers>
#include <type_traits>

namespace frame_utils::math
{
/**
 * @brief Floating-point radian to degree
 *
 */
template<std::floating_point T>
constexpr auto rad2deg(T x) -> T
{
	return x * 180 / std::numbers::pi_v<T>;
}

/**
 * @brief Integral radian to degree
 *
 */
template<std::integral T>
constexpr auto rad2deg(T x) -> double
{
	return x * 180.0 / std::numbers::pi_v<double>;
}

/**
 * @brief Floating-point degree to radian
 *
 */
template<std::floating_point T>
constexpr auto deg2rad(T x) -> T
{
	return x * std::numbers::pi_v<T> / 180;
}

/**
 * @brief Integral degree to radian
 *
 */
template<std::integral T>
constexpr auto deg2rad(T x) -> double
{
	return x * std::numbers::pi_v<double> / 180.0;
}

/**
 * @brief Comparison function
 *
 */
template<typename T>
	requires std::is_arithmetic_v<T>
auto constexpr is_close(T x, T y) -> bool
{
	return std::abs(x - y) <= std::numeric_limits<T>::epsilon();
}

/**
 * @brief Comparison function with user-provided precision
 *
 */
template<std::floating_point T, std::floating_point Q>
auto constexpr is_close(T x, T y, Q epsilon) -> bool
{
	return std::abs(x - y) <= epsilon;
}

} // namespace frame_utils::math
