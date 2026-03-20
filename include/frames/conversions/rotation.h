#pragma once

#include <boost/outcome.hpp>
#include <boost/outcome/result.hpp>
#include <boost/outcome/success_failure.hpp>

#include <cmath>
#include "frames/coordinate_system/frame_convention.h"
#include "frames/geometry/error_code.h"
#include "frames/geometry/rotation.h"
#include "frames/math.h"

namespace frame_utils::geometry
{
struct YPR_Deg
{
	double yaw;
	double pitch;
	double roll;
};

struct YPR_Rad
{
	double yaw;
	double pitch;
	double roll;
};

/**
 * @brief Factory function for creating a rotation from a quaternion
 *
 */
template<coordinates::convention FrameConvention1, coordinates::convention FrameConvention2>
[[nodiscard]] constexpr auto make_rotation(double w, double x, double y, double z) noexcept
	-> boost::outcome_v2::result<Rotation<FrameConvention1, FrameConvention2>>
{
	const auto results = Rotation<FrameConvention1, FrameConvention2> { w, x, y, z };

	if (math::is_close(results.norm(), 0., std::numeric_limits<float>::epsilon())) {
		return error_code::RotationConstructionErrc::NonUnitQuaternion;
	}

	return results.normalised();
}

/**
 * @brief Factory function for creating a rotation from a quaternion
 *
 */
template<coordinates::convention FrameConvention1, coordinates::convention FrameConvention2, typename Quaternion>
[[nodiscard]] constexpr auto make_rotation(const Quaternion& quat) noexcept
	-> boost::outcome_v2::result<Rotation<FrameConvention1, FrameConvention2>>
{
	const auto results = Rotation<FrameConvention1, FrameConvention2> { quat.w, quat.x, quat.y, quat.z };

	if (math::is_close(results.norm(), 0., std::numeric_limits<float>::epsilon())) {
		return error_code::RotationConstructionErrc::NonUnitQuaternion;
	}

	return results.normalised();
}

/**
 * @brief Factory function for creating a rotation from yaw-pitch-roll angles (degrees)
 *
 * Source: https://www.sedris.org/wg8home/Documents/WG80485.pdf
 */
template<coordinates::convention FrameConvention1, coordinates::convention FrameConvention2>
[[nodiscard]] constexpr auto make_rotation(double yaw, double pitch, double roll)
	-> boost::outcome_v2::result<Rotation<FrameConvention1, FrameConvention2>>
{
	const auto roll_rad = math::deg2rad(roll);
	const auto pitch_rad = math::deg2rad(pitch);
	const auto yaw_rad = math::deg2rad(yaw);

	const auto cr = std::cos(roll_rad * 0.5);
	const auto sr = std::sin(roll_rad * 0.5);
	const auto cp = std::cos(pitch_rad * 0.5);
	const auto sp = std::sin(pitch_rad * 0.5);
	const auto cy = std::cos(yaw_rad * 0.5);
	const auto sy = std::sin(yaw_rad * 0.5);

	const auto results =
		Rotation<FrameConvention1, FrameConvention2> { cy * cp * cr + sy * sp * sr, cy * cp * sr - sy * sp * cr,
		                                               cy * sp * cr + sy * cp * sr, sy * cp * cr - cy * sp * sr };

	if (math::is_close(results.norm(), 0., std::numeric_limits<float>::epsilon())) {
		return error_code::RotationConstructionErrc::NonUnitQuaternion;
	}

	return results.normalised();
}

/**
 * @brief Factory function for creating a rotation from yaw-pitch-roll angles (degrees)
 *
 */
template<coordinates::convention FrameConvention1, coordinates::convention FrameConvention2>
[[nodiscard]] constexpr auto make_rotation(const YPR_Deg& ypr)
	-> boost::outcome_v2::result<Rotation<FrameConvention1, FrameConvention2>>
{
	return make_rotation<FrameConvention1, FrameConvention2>(ypr.yaw, ypr.pitch, ypr.roll);
}

/**
 * @brief Factory function for creating a rotation from yaw-pitch-roll angles (radian)
 *
 */
template<coordinates::convention FrameConvention1, coordinates::convention FrameConvention2>
[[nodiscard]] constexpr auto make_rotation(const YPR_Rad& ypr)
	-> boost::outcome_v2::result<Rotation<FrameConvention1, FrameConvention2>>
{
	return make_rotation<FrameConvention1, FrameConvention2>(
		math::rad2deg(ypr.yaw), math::rad2deg(ypr.pitch), math::rad2deg(ypr.roll)
	);
}

/**
 * @brief Extract yaw pitch roll angles (degrees)
 *
 * Source: https://www.sedris.org/wg8home/Documents/WG80485.pdf
 */
template<coordinates::convention FrameConvention1, coordinates::convention FrameConvention2>
[[nodiscard]] constexpr auto to_ypr_deg(const Rotation<FrameConvention1, FrameConvention2>& rotation) -> YPR_Deg
{
	// pitch (y-axis rotation) — check first for gimbal lock
	const auto sinp = 2 * (rotation.getX() * rotation.getZ() - rotation.getW() * rotation.getY());

	if (math::is_close(std::abs(sinp), 1.0)) {
		// Gimbal lock: roll and yaw are coupled, only their sum/difference
		// is determinable. Convention: set roll = 0, absorb into yaw.
		const auto pitch = sinp > 0 ? -std::numbers::pi_v<double> / 2 : std::numbers::pi_v<double> / 2;
		const auto yaw = std::atan2(
			rotation.getW() * rotation.getZ() - rotation.getX() * rotation.getY(),
			0.5 - rotation.getX() * rotation.getX() - rotation.getZ() * rotation.getZ()
		);
		return { math::rad2deg(yaw), math::rad2deg(pitch), 0.0 };
	}

	// roll (x-axis rotation)
	const auto sinr_cosp = (rotation.getW() * rotation.getX() + rotation.getY() * rotation.getZ());
	const auto cosr_cosp = 0.5 - (rotation.getX() * rotation.getX() + rotation.getY() * rotation.getY());
	const auto roll = std::atan2(sinr_cosp, cosr_cosp);

	// pitch (normal case)
	const auto pitch = std::asin(-sinp);

	// yaw (z-axis rotation)
	const auto siny_cosp = (rotation.getW() * rotation.getZ() + rotation.getX() * rotation.getY());
	const auto cosy_cosp = 0.5 - (rotation.getY() * rotation.getY() + rotation.getZ() * rotation.getZ());
	const auto yaw = std::atan2(siny_cosp, cosy_cosp);
	return { math::rad2deg(yaw), math::rad2deg(pitch), math::rad2deg(roll) };
}

/**
 * @brief Extract yaw pitch roll angles (radian)
 *
 */
template<coordinates::convention FrameConvention1, coordinates::convention FrameConvention2>
[[nodiscard]] constexpr auto to_ypr_rad(const Rotation<FrameConvention1, FrameConvention2>& rotation) -> YPR_Rad
{
	const auto in_deg = to_ypr_deg(rotation);
	return { math::deg2rad(in_deg.yaw), math::deg2rad(in_deg.pitch), math::deg2rad(in_deg.roll) };
}

/**
 * @brief Convert to rotation matrix
 *
 */
template<coordinates::convention FrameConvention1, coordinates::convention FrameConvention2>
[[nodiscard]] constexpr auto to_rotmat(const Rotation<FrameConvention1, FrameConvention2>& rotation)
	-> std::array<std::array<double, 3>, 3>
{
	std::array<std::array<double, 3>, 3> results {};
	results[0][0] = 2 * (rotation.getW() * rotation.getW() + rotation.getX() * rotation.getX()) - 1;
	results[0][1] = 2 * (rotation.getX() * rotation.getY() - rotation.getW() * rotation.getZ());
	results[0][2] = 2 * (rotation.getX() * rotation.getZ() + rotation.getW() * rotation.getY());
	results[1][1] = 2 * (rotation.getW() * rotation.getW() + rotation.getY() * rotation.getY()) - 1;
	results[1][2] = 2 * (rotation.getY() * rotation.getZ() - rotation.getW() * rotation.getX());
	results[2][2] = 2 * (rotation.getW() * rotation.getW() + rotation.getZ() * rotation.getZ()) - 1;
	results[1][0] = 2 * (rotation.getX() * rotation.getY() + rotation.getW() * rotation.getZ());
	results[2][0] = 2 * (rotation.getX() * rotation.getZ() - rotation.getW() * rotation.getY());
	results[2][1] = 2 * (rotation.getY() * rotation.getZ() + rotation.getW() * rotation.getX());

	return results;
}

}