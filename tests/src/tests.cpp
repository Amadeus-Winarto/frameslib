#include <iostream>

#include "frames/conversions/rotation.h"
#include "frames/frames.h"

#ifdef HAS_ROS
#include "geometry_msgs/Quaternion.h"
#include "tf2/LinearMath/Quaternion.h"
#endif

namespace tests
{
using namespace frame_utils::coordinates;
using namespace frame_utils::geometry;
using namespace frame_utils::math;

template<typename R1, typename R2>
concept summable = requires(R1 v1, R2 v2) { v1 + v2; };

constexpr void test_translation()
{
	// Test 1: Position is a translation to some arbitrary point
	constexpr auto x = Position<odom> { 1, 2, 3 };
	constexpr auto y = Translation<Frame<World, ENU>, __ArbitraryOrigin> { 1, 2, 3 };
	static_assert(x == y);

	// Test 2: Translation can be joined together
	constexpr auto a = Translation<Frame<World, ENU>, Vehicle> { 1, 2, 3 };
	constexpr auto b = Translation<Frame<Vehicle, ENU>, __ArbitraryOrigin> { 2, 3, 4 };
	constexpr auto c = Translation<Frame<World, ENU>, __ArbitraryOrigin> { 3, 5, 7 };
	static_assert(a + b == c);

	// Test 3: Translation can change direction
	static_assert(inverse(a) == Translation<Frame<Vehicle, ENU>, World> { -1, -2, -3 });
}

constexpr void test_position()
{
	// Test 1: Addition of position
	constexpr auto p1 = Position<odom> { 1, 2, 3 };
	constexpr auto p2 = Position<odom> { 4, 5, 6 };
	static_assert(p1 + p2 == Position<odom>(5, 7, 9), "Addition of position of the same frame fails!");

	// Test 2: Scaling of position
	constexpr auto temp = Position<odom>(5, 10, 15);
	constexpr auto scaled = 5.0 * p1;
	static_assert(scaled == temp, "Scaling of position fails!");

	// Test 3: Addition of positions of same origin but different frames should not compile!
	constexpr auto p4 = Position<odom_ned> { 1, 3, 5 };
	static_assert(!summable<decltype(p1), decltype(p4)>);

	// Test 4: Addition of positions of different origin but same frames should not compile!
	constexpr auto p5 = Position<base_link> { 1, 3, 5 };
	static_assert(!summable<decltype(p1), decltype(p5)>);

	// Test 5: Adding custom origins
	struct Left_Camera : public Origin
	{ };

	static_assert(origin<Left_Camera>, "Creation of custom origin fails!");
	using LeftCamOptical = Frame<Left_Camera, RDF>;

	// Defines an object that is 2m to the right and 3m in front of the left
	// camera
	constexpr auto left_cam_object = Position<LeftCamOptical> { 2, 0, 3 };
	static_assert(left_cam_object == left_cam_object);
}

constexpr auto test_rotations() -> void
{
	// Test 1a: Compose with identity
	constexpr auto eye = Rotation<ENU, ENU> { 1, 0, 0, 0 };
	static_assert(eye(ENUtoNED) == ENUtoNED, "Identity rotation fails!");

	// Test 1b: Compose with Equality check
	static_assert(ENUtoNED != NEDtoENU, "Rotations are treated the same despite different frame conventions!");
	static_assert(
		ENUtoNED(NEDtoENU) == static_cast<Rotation<ENU, ENU>>(Identity), "Same rotation is treated differently!"
	);
	static_assert(eye == static_cast<Rotation<ENU, ENU>>(Identity), "Same rotation is treated differently!");

	// Test 2: Norm of quaternion
	static_assert(is_close(eye.norm(), 1.0), "Norm of identity quaternion is not 1!");
	static_assert(is_close(ENUtoNED.norm(), 1.0), "Norm of unit quaternion is not 1!");

	// Test 3: Inverse of quaternion
	static_assert(ENUtoNED.inverse() == static_cast<Rotation<NED, ENU>>(ENUtoNED), "Inverse of unit quaternion fails!");
	static_assert(ENUtoNED.inverse() == NEDtoENU, "Inverse of unit quaternion fails!");

	constexpr auto q2 = Rotation<ENU, __ArbitraryConvention> { 0.9961947, 0, 0, 0.0871557 }; // 10 degrees about z-axis
	static_assert(
		q2.inverse() == Rotation<__ArbitraryConvention, ENU> { -0.9961947, 0, 0, 0.0871557 },
		"Inverse of generic quaternion fails"
	);

	// Test 4: Equality of quaternions
	static_assert(NEDtoENU == NEDtoENU, "Quaternion equality fails!");
	static_assert(NEDtoENU == -1 * NEDtoENU, "Quaternion equality fails");

	// Test 5: Quaternion normalisation
	static_assert(NEDtoENU.normalised() == NEDtoENU, "Quaternion normalisation fails!");
	static_assert(q2.normalised() == q2, "Quaternion normalisation fails!");

	// Test 6: Relative Rotation of quaternions
	constexpr auto q3 = static_cast<Rotation<NED, __ArbitraryConvention>>(q2);
	constexpr auto results = ENUtoNED(q3);

	constexpr auto qr = results(q3.inverse());
	static_assert(qr == ENUtoNED, "Rotation of quaternion fails!");
	static_assert(qr.normalised() == ENUtoNED, "Rotation of quaternion fails!");

	// Test 7a: Factory function from quaternion
	constexpr auto maybeCustom_ENUtoNED1 = make_rotation<ENU, NED>(0., sqrt2 / 2, sqrt2 / 2, 0.);
	static_assert(
		!maybeCustom_ENUtoNED1.has_failure(),
		"Rotation factory function fails! - Pre-condition violation triggered despite no violation"
	);
	static_assert(
		maybeCustom_ENUtoNED1.value() == ENUtoNED,
		"Rotation factory function fails! - Unable to get value despite not an error"
	);

	// Test 7b: Factory function from yaw pitch roll
	constexpr auto maybeCustom_ENUtoNED2 = make_rotation<ENU, NED>(90., 0., 180.);
	static_assert(
		!maybeCustom_ENUtoNED2.has_failure(),
		"Rotation factory function fails! - Pre-condition violation triggered despite no violation"
	);
	static_assert(
		maybeCustom_ENUtoNED2.value() == ENUtoNED,
		"Rotation factory function fails! - YPR conversion to quaternion is incorrect!"
	);

	constexpr auto maybeCustom_NEDtoENU = make_rotation<NED, ENU>(90., 0., 180.);
	static_assert(
		!maybeCustom_NEDtoENU.has_failure(),
		"Rotation factory function fails! - Pre-condition violation triggered despite no violation"
	);
	static_assert(
		maybeCustom_NEDtoENU.value() == NEDtoENU,
		"Rotation factory function fails! - YPR conversion to quaternion is incorrect!"
	);

	// Test 7c: Factory function from yaw pitch roll - Test taken from
	// https://www.mathworks.com/help/aerotbx/ug/angle2quat.html
	constexpr auto check1 = make_rotation<ENU, NED>(rad2deg(0.7854), rad2deg(0.1), rad2deg(0.));
	constexpr auto check2 = make_rotation<ENU, NED>(0.9227, -0.0191, 0.0462, 0.3822);
	static_assert(!check1.has_failure());
	static_assert(is_close(check1.value().getW(), check2.value().getW(), 0.00001));
	static_assert(is_close(check1.value().getX(), check2.value().getX(), 0.0001));
	static_assert(is_close(check1.value().getY(), check2.value().getY(), 0.0001));
	static_assert(is_close(check1.value().getZ(), check2.value().getZ(), 0.00001));

	// TODO: Currently does not compile due to boost::system::error_category not being constexpr (cpp20 feature)
	// Test 8: Non-unit quaternion rejection
	// constexpr auto failed_rotation = make_rotation<ENU, NED>(0, 0, 0, 0);
	// static_assert(failed_rotation.as_failure(), "Rotation from ENU to NED should not compile!");
}

constexpr void test_rotation_matrix()
{
	// Test 1: Rotation matrix of identity quaternion
	{
		constexpr auto eye = Rotation<ENU, ENU> { 1, 0, 0, 0 };
		constexpr auto R = to_rotmat(eye);
		static_assert(is_close(R[0][0], 1.0) && is_close(R[1][1], 1.0) && is_close(R[2][2], 1.0));
		static_assert(is_close(R[0][1], 0.0) && is_close(R[0][2], 0.0));
		static_assert(is_close(R[1][0], 0.0) && is_close(R[1][2], 0.0));
		static_assert(is_close(R[2][0], 0.0) && is_close(R[2][1], 0.0));
	}

	// Test 2: 90-deg rotation about z-axis — NOT symmetric, exposes the old bug
	// scipy reference: [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
	{
		constexpr auto rot = Rotation<ENU, __ArbitraryConvention> { sqrt2 / 2, 0, 0, sqrt2 / 2 };
		constexpr auto R = to_rotmat(rot);
		static_assert(is_close(R[0][0], 0.0, 1e-10));
		static_assert(is_close(R[0][1], -1.0, 1e-10));
		static_assert(is_close(R[1][0], 1.0, 1e-10), "R[1][0] must be +1, not -1 (old symmetric bug)");
		static_assert(is_close(R[1][1], 0.0, 1e-10));
		static_assert(is_close(R[2][2], 1.0, 1e-10));
	}

	// Test 3: 120-deg rotation about (1,1,1) — fully asymmetric
	// scipy reference: [[0, 0, 1], [1, 0, 0], [0, 1, 0]]
	{
		constexpr auto rot = Rotation<ENU, __ArbitraryConvention> { 0.5, 0.5, 0.5, 0.5 };
		constexpr auto R = to_rotmat(rot);
		static_assert(is_close(R[0][0], 0.0, 1e-10));
		static_assert(is_close(R[0][1], 0.0, 1e-10));
		static_assert(is_close(R[0][2], 1.0, 1e-10));
		static_assert(is_close(R[1][0], 1.0, 1e-10));
		static_assert(is_close(R[1][1], 0.0, 1e-10));
		static_assert(is_close(R[1][2], 0.0, 1e-10));
		static_assert(is_close(R[2][0], 0.0, 1e-10));
		static_assert(is_close(R[2][1], 1.0, 1e-10));
		static_assert(is_close(R[2][2], 0.0, 1e-10));
	}

	// Test 4: ENUtoNED — scipy reference: [[0, 1, 0], [1, 0, 0], [0, 0, -1]]
	{
		constexpr auto R = to_rotmat(ENUtoNED);
		static_assert(is_close(R[0][0], 0.0, 1e-10));
		static_assert(is_close(R[0][1], 1.0, 1e-10));
		static_assert(is_close(R[1][0], 1.0, 1e-10));
		static_assert(is_close(R[1][1], 0.0, 1e-10));
		static_assert(is_close(R[2][2], -1.0, 1e-10));
	}

	// Test 5: General YPR (45, 30, 15) — scipy reference values
	{
		constexpr auto rot = make_rotation<ENU, __ArbitraryConvention>(45., 30., 15.).value();
		constexpr auto R = to_rotmat(rot);
		// scipy: R[0][1] = -0.5915..., R[1][0] = 0.6124... (different signs → not symmetric)
		static_assert(is_close(R[0][0], 6.123724356957946e-01, 1e-6));
		static_assert(is_close(R[0][1], -5.915063509461097e-01, 1e-6));
		static_assert(is_close(R[0][2], 5.245190528383289e-01, 1e-6));
		static_assert(is_close(R[1][0], 6.123724356957946e-01, 1e-6));
		static_assert(is_close(R[1][1], 7.745190528383290e-01, 1e-6));
		static_assert(is_close(R[1][2], 1.584936490538903e-01, 1e-6));
		static_assert(is_close(R[2][0], -4.999999999999999e-01, 1e-6));
		static_assert(is_close(R[2][1], 2.241438680420134e-01, 1e-6));
		static_assert(is_close(R[2][2], 8.365163037378079e-01, 1e-6));
	}

	// Test 6: R^T * R = I (orthogonality check for a general rotation)
	{
		constexpr auto rot = make_rotation<ENU, __ArbitraryConvention>(45., 30., 15.).value();
		constexpr auto R = to_rotmat(rot);
		// Compute R^T * R manually
		constexpr auto r00 = R[0][0] * R[0][0] + R[1][0] * R[1][0] + R[2][0] * R[2][0];
		constexpr auto r01 = R[0][0] * R[0][1] + R[1][0] * R[1][1] + R[2][0] * R[2][1];
		constexpr auto r11 = R[0][1] * R[0][1] + R[1][1] * R[1][1] + R[2][1] * R[2][1];
		constexpr auto r22 = R[0][2] * R[0][2] + R[1][2] * R[1][2] + R[2][2] * R[2][2];
		static_assert(is_close(r00, 1.0, 1e-10), "R^T*R diagonal must be 1");
		static_assert(is_close(r01, 0.0, 1e-10), "R^T*R off-diagonal must be 0");
		static_assert(is_close(r11, 1.0, 1e-10), "R^T*R diagonal must be 1");
		static_assert(is_close(r22, 1.0, 1e-10), "R^T*R diagonal must be 1");
	}
}

constexpr void test_rotation_conversions()
{
	// Test 1: Rotation conversion from quaternion to yaw pitch roll
	{
		constexpr auto yaw = 90.;
		constexpr auto pitch = 0.;
		constexpr auto roll = 180.0;

		constexpr auto rotation = make_rotation<ENU, NED>(yaw, pitch, roll).value();
		constexpr auto results = to_ypr_deg(rotation);
		static_assert(
			is_close(results.yaw, yaw, std::numeric_limits<float>::epsilon()), "Rotation conversion fails! - Yaw"
		);
		static_assert(
			is_close(results.pitch, pitch, std::numeric_limits<float>::epsilon()), "Rotation conversion fails! - Pitch"
		);
		static_assert(
			is_close(results.roll, roll, std::numeric_limits<float>::epsilon()), "Rotation conversion fails! - Roll"
		);

		constexpr auto rotation2 = make_rotation<ENU, NED>(results.yaw, results.pitch, results.roll).value();
		static_assert(rotation == rotation2, "Rotation conversion fails!");
	}

	// Test 2: Rotation conversion from quaternion to yaw pitch roll
	{
		constexpr auto yaw2 = 180.;
		constexpr auto pitch2 = 0.;
		constexpr auto roll2 = 0.;

		constexpr auto r2 = make_rotation<ENU, NED>(yaw2, pitch2, roll2).value();
		constexpr auto results2 = to_ypr_deg(r2);
		static_assert(
			is_close(results2.yaw, yaw2, std::numeric_limits<float>::epsilon()), "Rotation conversion fails! - Yaw"
		);
		static_assert(
			is_close(results2.pitch, pitch2, std::numeric_limits<float>::epsilon()),
			"Rotation conversion fails! - Pitch"
		);
		static_assert(
			is_close(results2.roll, roll2, std::numeric_limits<float>::epsilon()), "Rotation conversion fails! - Roll"
		);

		constexpr auto r2_b = make_rotation<ENU, NED>(results2.yaw, results2.pitch, results2.roll).value();
		static_assert(r2 == r2_b, "Rotation conversion fails!");
	}

	// Test 3: Rotation conversion from quaternion to yaw pitch roll
	{
		constexpr auto yaw = 179.;
		constexpr auto pitch = 0.;
		constexpr auto roll = 180.0;

		constexpr auto rotation = make_rotation<ENU, NED>(yaw, pitch, roll).value();
		constexpr auto results = to_ypr_deg(rotation);

		static_assert(is_close(results.yaw, yaw, 0.000001), "Rotation conversion fails! - Yaw");
		static_assert(
			is_close(results.pitch, pitch, std::numeric_limits<float>::epsilon()), "Rotation conversion fails! - Pitch"
		);
		static_assert(
			is_close(results.roll, roll, std::numeric_limits<float>::epsilon()), "Rotation conversion fails! - Roll"
		);

		constexpr auto rotation2 = make_rotation<ENU, NED>(results.yaw, results.pitch, results.roll).value();
		static_assert(rotation == rotation2, "Rotation conversion fails!");
	}

	// Test 4: Gimbal lock at pitch = +90° (sinp = -1)
	{
		constexpr auto rotation = make_rotation<ENU, NED>(45., 90., 30.).value();
		constexpr auto results = to_ypr_deg(rotation);
		// At pitch=+90°, only yaw-roll is determinable. Convention: roll=0, yaw = 45-30 = 15.
		static_assert(is_close(results.pitch, 90., 0.000001));
		static_assert(is_close(results.roll, 0.0));
		static_assert(is_close(results.yaw, 15., 0.00001));
		// Round-trip: reconstructed quaternion matches original
		constexpr auto rotation2 = make_rotation<ENU, NED>(results.yaw, results.pitch, results.roll).value();
		static_assert(rotation == rotation2);
	}

	// Test 5: Gimbal lock at pitch = -90° (sinp = +1)
	{
		constexpr auto rotation = make_rotation<ENU, NED>(30., -90., 10.).value();
		constexpr auto results = to_ypr_deg(rotation);
		// At pitch=-90°, only yaw+roll is determinable. Convention: roll=0, yaw = 30+10 = 40.
		static_assert(is_close(results.pitch, -90., 0.000001));
		static_assert(is_close(results.roll, 0.0));
		static_assert(is_close(results.yaw, 40., 0.00001));
		constexpr auto rotation2 = make_rotation<ENU, NED>(results.yaw, results.pitch, results.roll).value();
		static_assert(rotation == rotation2);
	}
}

/**
 * @brief Compile-time unit tests for orientations
 *
 */
constexpr void test_orientations()
{
	// Test 1a: Change frame of position
	constexpr auto p1 = Position<odom> { 1, 2, 3 };
	constexpr auto p2 = Position<odom_ned> { 2, 1, -3 };
	constexpr auto rotation_result = ENUtoNED * p1;
	static_assert(rotation_result == p2, "Rotation of position fails!");

	constexpr auto rotation_result2 = FRDtoRDF * (NEDtoFRD * p2);
	static_assert(rotation_result2 == Position<Frame<World, RDF>> { 1, -3, 2 });

	// Test 2: Change frame of orientation
	constexpr auto ENU_Quaternion = make_rotation<ENU, FLU>(-103.123, 4.947, 1.791).value();
	constexpr auto NED_Quaternion = make_rotation<NED, FRD>(-166.877, -4.947, 1.792).value();

	constexpr auto NED_Quaternion_custom = NEDtoENU * ENU_Quaternion * FLUtoFRD;
	static_assert(std::is_same_v<decltype(NED_Quaternion), decltype(NED_Quaternion_custom)>);
	static_assert(is_close(NED_Quaternion.getW(), NED_Quaternion_custom.getW(), 0.000001));
	static_assert(is_close(NED_Quaternion.getX(), NED_Quaternion_custom.getX(), 0.00001));
	static_assert(is_close(NED_Quaternion.getY(), NED_Quaternion_custom.getY(), 0.00001));
	static_assert(is_close(NED_Quaternion.getZ(), NED_Quaternion_custom.getZ(), 0.000001));

	// TODO: The following doesn't compile due to lack of precision. Need to find a way to fix this.
	// static_assert(NED_Quaternion == NED_Quaternion_custom);
}

auto main() -> int
{
	// Run tests at compile time
	test_translation();
	test_position();
	test_rotations();
	test_rotation_matrix();
	test_rotation_conversions();
	test_orientations();

	// Run examples at compile-time

	std::cout << "ALL TESTS PASSED!" << std::endl;
	return 0;
}
}