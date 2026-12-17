#include <cmath>
#include <cstdlib>

#include <gtest/gtest.h>

#include "filters/motion_model.hpp"
#include "test_helpers.hpp"

namespace motion_model = msf_localization_core::motion_model;
using namespace msf_test;

TEST(MotionModel, WrapAngleMapsToMinusPiPi) {
  EXPECT_NEAR(motion_model::wrap_angle(0.5), 0.5, 1e-15);
  EXPECT_NEAR(motion_model::wrap_angle(kPi + 0.1), -kPi + 0.1, 1e-12);
  EXPECT_NEAR(motion_model::wrap_angle(-kPi - 0.1), kPi - 0.1, 1e-12);
  EXPECT_NEAR(motion_model::wrap_angle(4.0 * kPi + 0.2), 0.2, 1e-12);
  EXPECT_NEAR(motion_model::wrap_angle(-7.0), -7.0 + 2.0 * kPi, 1e-12);
}

TEST(MotionModel, RotationIsProperOrthonormal) {
  for (int i = 0; i < 20; ++i) {
    const Eigen::Vector3d rpy = Eigen::Vector3d::Random() * 3.0;
    const Eigen::Matrix3d R = motion_model::rotation(rpy(0), rpy(1), rpy(2));

    EXPECT_TRUE(matrices_near(R * R.transpose(), Eigen::Matrix3d::Identity(), 1e-12));
    EXPECT_NEAR(R.determinant(), 1.0, 1e-12);
  }
}

TEST(MotionModel, RotationFollowsZyxConvention) {
  const double roll = 0.3, pitch = -0.4, yaw = 1.1;

  const Eigen::Matrix3d expected =
      (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
          .toRotationMatrix();

  EXPECT_TRUE(matrices_near(motion_model::rotation(roll, pitch, yaw), expected, 1e-12));
}

TEST(MotionModel, EulerRateIsIdentityWhenLevel) {
  EXPECT_TRUE(matrices_near(motion_model::euler_rate(0.0, 0.0),
                            Eigen::Matrix3d::Identity(), 1e-15));
}

TEST(MotionModel, EulerRateMatchesNumericalDerivative) {
  // integrating the body rate w over a short time must give the same rotation
  // as integrating the euler rates E * w
  const double roll = 0.2, pitch = -0.3, yaw = 0.7;
  const Eigen::Vector3d w(0.05, -0.08, 0.3);
  constexpr double dt = 1e-6;

  const Eigen::Matrix3d R0 = motion_model::rotation(roll, pitch, yaw);
  const Eigen::Matrix3d R_body =
      R0 * Eigen::AngleAxisd(w.norm() * dt, w.normalized()).toRotationMatrix();

  const Eigen::Vector3d rpy =
      Eigen::Vector3d(roll, pitch, yaw) + motion_model::euler_rate(roll, pitch) * w * dt;
  const Eigen::Matrix3d R_euler = motion_model::rotation(rpy(0), rpy(1), rpy(2));

  EXPECT_TRUE(matrices_near(R_euler, R_body, 1e-11));
}

TEST(MotionModel, EulerRateInverseIsInverse) {
  const double roll = 0.2, pitch = -0.3;
  EXPECT_TRUE(matrices_near(motion_model::euler_rate_inverse(roll, pitch) *
                                motion_model::euler_rate(roll, pitch),
                            Eigen::Matrix3d::Identity(), 1e-14));

  // defined at pitch = 90° (where E is singular)
  EXPECT_TRUE(motion_model::euler_rate_inverse(roll, kPi / 2.0).allFinite());
}

TEST(MotionModel, EulerFromRotationInvertsRotation) {
  std::srand(3);
  for (int i = 0; i < 50; ++i) {
    const Eigen::Vector3d r = Eigen::Vector3d::Random();
    const Eigen::Vector3d rpy(r(0) * kPi, r(1) * (kPi / 2.0 - 1e-3), r(2) * kPi);

    EXPECT_TRUE(matrices_near(
        motion_model::euler_from_rotation(motion_model::rotation(rpy(0), rpy(1), rpy(2))),
        rpy, 1e-9))
        << "rpy = " << rpy.transpose();
  }
}

TEST(MotionModel, PropagateAppliesKinematics) {
  StateVector x = StateVector::Zero();
  x(6) = 2.0; // forward body velocity

  ControlVector u = ControlVector::Zero();
  u(0) = 1.0; // forward acceleration
  u(5) = 0.5; // yaw rate

  const StateVector next = motion_model::propagate(x, u, 0.1);

  EXPECT_NEAR(next(0), 2.0 * 0.1 + 0.5 * 1.0 * 0.01, 1e-12); // v dt + a dt^2 / 2
  EXPECT_NEAR(next(5), 0.05, 1e-12);                        // w dt
  EXPECT_NEAR(next(6), 2.1, 1e-12);                         // v + a dt
}
