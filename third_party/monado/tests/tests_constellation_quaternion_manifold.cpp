// Copyright 2026, Beyley Cardellio
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief Tests for the constellation optimizer's quaternion and 2dof pose manifolds.
 * @author Beyley Cardellio <ep1cm1n10n123@gmail.com>
 */

#include "catch_amalgamated.hpp"

#include "constellation/optimizer/internal_math.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cmath>
#include <vector>

using namespace xrt::tracking::constellation::optimizer;

using Eigen::AngleAxisd;
using Eigen::Matrix;
using Eigen::Quaterniond;
using Eigen::Vector3d;

namespace {

constexpr double kEpsilon = 1e-9;

Quaterniond
axisAngle(double angle, const Vector3d &axis)
{
	return Quaterniond(AngleAxisd(angle, axis.normalized()));
}

//! Base points, including the identity and ones near the pi boundary where the double cover matters most.
std::vector<Quaterniond>
basePoints()
{
	return {
	    Quaterniond::Identity(),
	    axisAngle(0.3, Vector3d(1, 0, 0)),
	    axisAngle(-1.2, Vector3d(4, -7, 3)),
	    axisAngle(2.5, Vector3d(-1, -2, -3)),
	    axisAngle(M_PI - 1e-3, Vector3d(-11, 23, 91)),
	    // Same rotation as the one above it, written with a negative w.
	    Quaterniond(-axisAngle(M_PI - 1e-3, Vector3d(-11, 23, 91)).coeffs()),
	};
}

//! Tangent steps, all strictly shorter than pi so that they are their own shortest representation.
std::vector<Vector3d>
tangentSteps()
{
	return {
	    Vector3d::Zero(),         Vector3d(1e-8, -2e-8, 3e-8), Vector3d(0.1, 0, 0),
	    Vector3d(0.2, -0.4, 0.3), Vector3d(-1.0, 0.5, 1.5),    Vector3d(1, -2, 0.5).normalized() * (M_PI - 1e-3),
	};
}

Quaterniond
plus(const Quaterniond &x, const Vector3d &delta)
{
	Quaterniond result;
	REQUIRE(QuaternionManifoldFunctor{}.Plus(x.coeffs().data(), delta.data(), result.coeffs().data()));
	return result;
}

Vector3d
minus(const Quaterniond &y, const Quaterniond &x)
{
	Vector3d result;
	REQUIRE(QuaternionManifoldFunctor{}.Minus(y.coeffs().data(), x.coeffs().data(), result.data()));
	return result;
}

//! Whether two unit quaternions are the same rotation, in either of their two signs.
void
requireSameRotation(const Quaterniond &a, const Quaterniond &b)
{
	CAPTURE(a.coeffs().transpose(), b.coeffs().transpose());
	const double distance = std::min((a.coeffs() - b.coeffs()).norm(), (a.coeffs() + b.coeffs()).norm());
	REQUIRE(distance < kEpsilon);
}

template <typename A, typename B>
void
requireNear(const Eigen::MatrixBase<A> &a, const Eigen::MatrixBase<B> &b)
{
	CAPTURE(a, b);
	REQUIRE(a.rows() == b.rows());
	REQUIRE(a.cols() == b.cols());
	REQUIRE((a - b).cwiseAbs().maxCoeff() < kEpsilon);
}

/*!
 * The sensor fusion marginalization prior relies on the minus jacobian being the left inverse of the plus jacobian at
 * the same point, for every manifold it puts a block on.
 */
void
requireMinusJacobianInvertsPlus(const ceres::Manifold &manifold, const double *x)
{
	const int ambient = manifold.AmbientSize();
	const int tangent = manifold.TangentSize();

	Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> plus_jacobian(ambient, tangent);
	Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> minus_jacobian(tangent, ambient);

	REQUIRE(manifold.PlusJacobian(x, plus_jacobian.data()));
	REQUIRE(manifold.MinusJacobian(x, minus_jacobian.data()));

	requireNear(minus_jacobian * plus_jacobian, Eigen::MatrixXd::Identity(tangent, tangent));
}

/*
 *
 * 2dof pose manifold helpers
 *
 */

typedef Matrix<double, kPoseStateSize, 1> PoseVector;

PoseVector
makePose(const Vector3d &translation, const Quaterniond &rotation)
{
	PoseVector pose;
	pose.segment<3>(kPoseStatePosStart) = translation;
	pose.segment<4>(kPoseStateRotStart) = rotation.coeffs();
	return pose;
}

Vector3d
poseTranslation(const PoseVector &pose)
{
	return pose.segment<3>(kPoseStatePosStart);
}

Quaterniond
poseRotation(const PoseVector &pose)
{
	return Quaterniond(Eigen::Vector4d(pose.segment<4>(kPoseStateRotStart)));
}

/*!
 * Orientations for the 2dof camera, built the way the old Euler parameterization did, `Rz(roll) * Rx(pitch)`, so the
 * ones where that parameterization lost a direction are included: rolled onto either side.
 */
std::vector<Quaterniond>
twoDofBaseRotations()
{
	const auto tilt = [](double pitch, double roll) {
		return axisAngle(roll, Vector3d::UnitZ()) * axisAngle(pitch, Vector3d::UnitX());
	};

	std::vector<Quaterniond> rotations = basePoints();

	rotations.push_back(tilt(0.2, 0.1));                    // Roughly level
	rotations.push_back(tilt(0.0, M_PI / 2));               // On its side
	rotations.push_back(tilt(0.4, -M_PI / 2));              // On its other side, pitched
	rotations.push_back(tilt(0.0, M_PI));                   // Upside-down
	rotations.push_back(tilt(M_PI / 2, 0.0));               // Pointing straight along gravity
	rotations.push_back(axisAngle(0.7, Vector3d::UnitY())); // Yawed

	return rotations;
}

std::vector<PoseVector>
twoDofBasePoses()
{
	std::vector<PoseVector> poses;
	for (const Quaterniond &q : twoDofBaseRotations()) {
		// The anchor camera sits at the origin, but the manifold should leave any translation alone.
		poses.push_back(makePose(Vector3d::Zero(), q));
		poses.push_back(makePose(Vector3d(0.5, -1.0, 2.0), q));
	}
	return poses;
}

//! 2dof steps, all strictly shorter than pi.
std::vector<Eigen::Vector2d>
twoDofSteps()
{
	return {
	    Eigen::Vector2d::Zero(),
	    Eigen::Vector2d(1e-8, -2e-8),
	    Eigen::Vector2d(0.1, 0),
	    Eigen::Vector2d(0, -0.1),
	    Eigen::Vector2d(0.3, -0.4),
	    Eigen::Vector2d(-1.0, 1.5),
	    Eigen::Vector2d(1, -2).normalized() * (M_PI - 1e-3),
	};
}

//! The world-frame rotation vector a 2dof step applies: pitch about X, roll about Z, never yaw about Y.
Vector3d
twoDofStepAxis(const Eigen::Vector2d &delta)
{
	return Vector3d(delta.x(), 0, delta.y());
}

PoseVector
twoDofPlus(const PoseVector &x, const Eigen::Vector2d &delta)
{
	PoseVector result;
	REQUIRE(TwoDofPoseManifoldFunctor{}.Plus(x.data(), delta.data(), result.data()));
	return result;
}

Eigen::Vector2d
twoDofMinus(const PoseVector &y, const PoseVector &x)
{
	Eigen::Vector2d result;
	REQUIRE(TwoDofPoseManifoldFunctor{}.Minus(y.data(), x.data(), result.data()));
	return result;
}

} // namespace

TEST_CASE("QuaternionManifoldFunctor Plus")
{
	SECTION("A zero step stays put")
	{
		for (const Quaterniond &x : basePoints()) {
			requireNear(plus(x, Vector3d::Zero()).coeffs(), x.coeffs());
		}
	}

	SECTION("Steps are applied on the right, in the local frame")
	{
		for (const Quaterniond &x : basePoints()) {
			for (const Vector3d &delta : tangentSteps()) {
				CAPTURE(x.coeffs().transpose(), delta.transpose());

				const Quaterniond expected =
				    delta.norm() == 0.0 ? x : x * axisAngle(delta.norm(), delta.normalized());

				requireSameRotation(plus(x, delta), expected);
			}
		}
	}

	SECTION("The result stays a unit quaternion")
	{
		for (const Quaterniond &x : basePoints()) {
			for (const Vector3d &delta : tangentSteps()) {
				CAPTURE(x.coeffs().transpose(), delta.transpose());
				REQUIRE_THAT(plus(x, delta).norm(), Catch::Matchers::WithinAbs(1.0, kEpsilon));
			}
		}
	}
}

TEST_CASE("QuaternionManifoldFunctor Minus")
{
	SECTION("A point minus itself is zero")
	{
		for (const Quaterniond &x : basePoints()) {
			CAPTURE(x.coeffs().transpose());
			requireNear(minus(x, x), Vector3d::Zero());
		}
	}

	SECTION("Minus undoes Plus")
	{
		for (const Quaterniond &x : basePoints()) {
			for (const Vector3d &delta : tangentSteps()) {
				CAPTURE(x.coeffs().transpose(), delta.transpose());
				requireNear(minus(plus(x, delta), x), delta);
			}
		}
	}

	SECTION("Plus undoes Minus")
	{
		for (const Quaterniond &x : basePoints()) {
			for (const Quaterniond &y : basePoints()) {
				CAPTURE(x.coeffs().transpose(), y.coeffs().transpose());
				requireSameRotation(plus(x, minus(y, x)), y);
			}
		}
	}

	SECTION("The sign of either quaternion does not matter")
	{
		for (const Quaterniond &x : basePoints()) {
			for (const Quaterniond &y : basePoints()) {
				CAPTURE(x.coeffs().transpose(), y.coeffs().transpose());

				const Quaterniond neg_x(-x.coeffs());
				const Quaterniond neg_y(-y.coeffs());
				const Vector3d expected = minus(y, x);

				requireNear(minus(neg_y, x), expected);
				requireNear(minus(y, neg_x), expected);
				requireNear(minus(neg_y, neg_x), expected);
			}
		}
	}

	SECTION("The shortest way round is taken")
	{
		const Vector3d axis = Vector3d(3, -1, 2).normalized();

		for (const Quaterniond &x : basePoints()) {
			CAPTURE(x.coeffs().transpose());

			// Three quarters of a turn one way is a quarter turn the other.
			const Quaterniond y = x * axisAngle(1.5 * M_PI, axis);
			requireNear(minus(y, x), -0.5 * M_PI * axis);

			for (const Quaterniond &other : basePoints()) {
				REQUIRE(minus(other, x).norm() <= M_PI + kEpsilon);
			}
		}
	}
}

TEST_CASE("QuaternionManifoldFunctor through Ceres")
{
	QuaternionManifold quaternion_manifold;
	PoseManifold pose_manifold;
	PoseWithVelocityManifold pose_velocity_manifold;

	REQUIRE(quaternion_manifold.AmbientSize() == 4);
	REQUIRE(quaternion_manifold.TangentSize() == 3);

	SECTION("Quaternion minus jacobian is the left inverse of plus jacobian")
	{
		for (const Quaterniond &q : basePoints()) {
			CAPTURE(q.coeffs().transpose());
			requireMinusJacobianInvertsPlus(quaternion_manifold, q.coeffs().data());
		}
	}

	SECTION("Pose minus jacobian is the left inverse of plus jacobian")
	{
		for (const Quaterniond &q : basePoints()) {
			CAPTURE(q.coeffs().transpose());

			Matrix<double, 7, 1> pose;
			pose << 0.5, -1.0, 2.0, q.coeffs();
			requireMinusJacobianInvertsPlus(pose_manifold, pose.data());
		}
	}

	SECTION("Pose with velocity minus jacobian is the left inverse of plus jacobian")
	{
		for (const Quaterniond &q : basePoints()) {
			CAPTURE(q.coeffs().transpose());

			Matrix<double, 10, 1> pose_velocity;
			pose_velocity << 0.5, -1.0, 2.0, q.coeffs(), 0.1, 0.2, -0.3;
			requireMinusJacobianInvertsPlus(pose_velocity_manifold, pose_velocity.data());
		}
	}
}

TEST_CASE("TwoDofPoseManifoldFunctor Plus")
{
	SECTION("A zero step stays put")
	{
		for (const PoseVector &x : twoDofBasePoses()) {
			CAPTURE(x.transpose());
			requireNear(twoDofPlus(x, Eigen::Vector2d::Zero()), x);
		}
	}

	SECTION("Translation is never touched")
	{
		for (const PoseVector &x : twoDofBasePoses()) {
			for (const Eigen::Vector2d &delta : twoDofSteps()) {
				CAPTURE(x.transpose(), delta.transpose());
				REQUIRE(poseTranslation(twoDofPlus(x, delta)) == poseTranslation(x));
			}
		}
	}

	SECTION("Steps are applied on the left, about world X and Z only")
	{
		for (const PoseVector &x : twoDofBasePoses()) {
			for (const Eigen::Vector2d &delta : twoDofSteps()) {
				CAPTURE(x.transpose(), delta.transpose());

				const Vector3d axis = twoDofStepAxis(delta);
				const Quaterniond expected =
				    axis.norm() == 0.0 ? poseRotation(x)
				                       : axisAngle(axis.norm(), axis.normalized()) * poseRotation(x);

				requireSameRotation(poseRotation(twoDofPlus(x, delta)), expected);
			}
		}
	}

	SECTION("The result stays a unit quaternion")
	{
		for (const PoseVector &x : twoDofBasePoses()) {
			for (const Eigen::Vector2d &delta : twoDofSteps()) {
				CAPTURE(x.transpose(), delta.transpose());
				REQUIRE_THAT(poseRotation(twoDofPlus(x, delta)).norm(),
				             Catch::Matchers::WithinAbs(1.0, kEpsilon));
			}
		}
	}

	SECTION("Both steps always tilt the camera, in independent directions")
	{
		/*
		 * What the anchor camera's pitch and roll pin down is which way is up in the camera's frame. The old
		 * Euler parameterization lost one of those directions when rolled onto its side, where its pitch
		 * turned into a yaw. With steps about world X and Z the two columns of d(up in camera)/d(delta) are
		 * the camera's view of world -Z and X, orthonormal at every orientation.
		 */
		using Jet = ceres::Jet<double, 2>;

		for (const PoseVector &x : twoDofBasePoses()) {
			CAPTURE(x.transpose());

			const Matrix<Jet, kPoseStateSize, 1> x_jet = x.cast<Jet>();
			const Eigen::Vector2<Jet> delta(Jet(0.0, 0), Jet(0.0, 1));
			Matrix<Jet, kPoseStateSize, 1> result;

			REQUIRE(TwoDofPoseManifoldFunctor{}.Plus(x_jet.data(), delta.data(), result.data()));

			const Eigen::Quaternion<Jet> q(Eigen::Vector4<Jet>(result.segment<4>(kPoseStateRotStart)));
			const Eigen::Vector3<Jet> world_up(Jet(0.0), Jet(-1.0), Jet(0.0)); // Y-down world
			const Eigen::Vector3<Jet> up_in_camera = q.conjugate() * world_up;

			Matrix<double, 3, 2> tilt_jacobian;
			for (int row = 0; row < 3; row++) {
				tilt_jacobian.row(row) = up_in_camera[row].v.transpose();
			}

			requireNear(tilt_jacobian.transpose() * tilt_jacobian, Eigen::Matrix2d::Identity());
		}
	}
}

TEST_CASE("TwoDofPoseManifoldFunctor Minus")
{
	SECTION("A point minus itself is zero")
	{
		for (const PoseVector &x : twoDofBasePoses()) {
			CAPTURE(x.transpose());
			requireNear(twoDofMinus(x, x), Eigen::Vector2d::Zero());
		}
	}

	SECTION("Minus undoes Plus")
	{
		for (const PoseVector &x : twoDofBasePoses()) {
			for (const Eigen::Vector2d &delta : twoDofSteps()) {
				CAPTURE(x.transpose(), delta.transpose());
				requireNear(twoDofMinus(twoDofPlus(x, delta), x), delta);
			}
		}
	}

	SECTION("The sign of either quaternion does not matter")
	{
		for (const PoseVector &x : twoDofBasePoses()) {
			for (const Eigen::Vector2d &delta : twoDofSteps()) {
				CAPTURE(x.transpose(), delta.transpose());

				const PoseVector y = twoDofPlus(x, delta);
				const PoseVector neg_x =
				    makePose(poseTranslation(x), Quaterniond(-poseRotation(x).coeffs()));
				const PoseVector neg_y =
				    makePose(poseTranslation(y), Quaterniond(-poseRotation(y).coeffs()));

				requireNear(twoDofMinus(neg_y, x), delta);
				requireNear(twoDofMinus(y, neg_x), delta);
				requireNear(twoDofMinus(neg_y, neg_x), delta);
			}
		}
	}

	SECTION("Translation is ignored")
	{
		for (const PoseVector &x : twoDofBasePoses()) {
			for (const Eigen::Vector2d &delta : twoDofSteps()) {
				CAPTURE(x.transpose(), delta.transpose());

				PoseVector y = twoDofPlus(x, delta);
				y.segment<3>(kPoseStatePosStart) += Vector3d(3, -2, 1);

				requireNear(twoDofMinus(y, x), delta);
			}
		}
	}
}

TEST_CASE("TwoDofPoseManifoldFunctor through Ceres")
{
	TwoDofPoseManifold manifold;

	REQUIRE(manifold.AmbientSize() == kPoseStateSize);
	REQUIRE(manifold.TangentSize() == 2);

	SECTION("Minus jacobian is the left inverse of plus jacobian")
	{
		for (const PoseVector &x : twoDofBasePoses()) {
			CAPTURE(x.transpose());
			requireMinusJacobianInvertsPlus(manifold, x.data());
		}
	}

	SECTION("Plus jacobian never moves the translation")
	{
		for (const PoseVector &x : twoDofBasePoses()) {
			CAPTURE(x.transpose());

			Matrix<double, kPoseStateSize, 2, Eigen::RowMajor> plus_jacobian;
			REQUIRE(manifold.PlusJacobian(x.data(), plus_jacobian.data()));

			requireNear(plus_jacobian.middleRows<3>(kPoseStatePosStart), Matrix<double, 3, 2>::Zero());
		}
	}
}
