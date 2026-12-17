#include <cmath>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "filters/ekf.hpp"
#include "filters/eskf.hpp"
#include "filters/motion_model.hpp"
#include "test_helpers.hpp"

using msf_localization_core::ErrorStateKalmanFilter;
using msf_localization_core::ExtendedKalmanFilter;
namespace motion_model = msf_localization_core::motion_model;
using namespace msf_test;

namespace {

/// d[x, y, z, roll, pitch, yaw, vx, vy, vz] / d[dp, dtheta, dv]
StateCovariance euler_jacobian(const StateVector &x) {
  StateCovariance T = StateCovariance::Identity();
  T.block<3, 3>(3, 3) = motion_model::euler_rate(x(3), x(4));
  return T;
}

/// x (+) dx: applies an error state [dp, dtheta, dv] to a state
StateVector apply_error(const StateVector &x, const StateVector &dx) {
  const double angle = dx.segment<3>(3).norm();
  Eigen::Matrix3d dR = Eigen::Matrix3d::Identity();
  if (angle > 0.0) {
    dR = Eigen::AngleAxisd(angle, dx.segment<3>(3) / angle).toRotationMatrix();
  }
  const Eigen::Matrix3d R = motion_model::rotation(x(3), x(4), x(5)) * dR;

  StateVector out;
  out << x.segment<3>(0) + dx.segment<3>(0), motion_model::euler_from_rotation(R),
      x.segment<3>(6) + dx.segment<3>(6);
  return out;
}

/// b (-) a: error state [dp, dtheta, dv] between two filters
StateVector error_between(const ErrorStateKalmanFilter &a,
                          const ErrorStateKalmanFilter &b) {
  const Eigen::AngleAxisd dq(a.get_orientation().inverse() * b.get_orientation());

  StateVector dx;
  dx << b.get_state().segment<3>(0) - a.get_state().segment<3>(0),
      dq.angle() * dq.axis(),
      b.get_state().segment<3>(6) - a.get_state().segment<3>(6);
  return dx;
}

/// Rotation matrix of the euler angles of a state
Eigen::Matrix3d rotation_of(const StateVector &x) {
  return motion_model::rotation(x(3), x(4), x(5));
}

} // namespace

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------

TEST(ErrorStateKalmanFilter, StartsAtInitialStateAndCovariance) {
  const ErrorStateKalmanFilter eskf(sample_state(), correlated_P0());

  // orientation is stored as a quaternion, so the euler angles are recovered
  // up to rounding
  EXPECT_TRUE(matrices_near(eskf.get_state(), sample_state(), 1e-12));
  EXPECT_TRUE(matrices_near(eskf.get_covariance(), correlated_P0(), 1e-12));
}

TEST(ErrorStateKalmanFilter, ErrorCovarianceUsesRotationVector) {
  // P_euler = T * P_error * T^T with T = diag(I, E(roll, pitch), I)
  const ErrorStateKalmanFilter eskf(sample_state(), correlated_P0());

  const StateCovariance T = euler_jacobian(sample_state());
  EXPECT_TRUE(matrices_near(T * eskf.get_error_covariance() * T.transpose(),
                            correlated_P0(), 1e-12));
}

// ---------------------------------------------------------------------------
// Nominal state prediction
// ---------------------------------------------------------------------------

TEST(ErrorStateKalmanFilter, StaysAtRestWithoutInput) {
  StateVector x0 = StateVector::Zero();
  x0.head<3>() << 3.0, -1.0, 2.0;

  ErrorStateKalmanFilter eskf(x0, default_P0());
  for (int k = 0; k < 100; ++k) {
    eskf.predict(ControlVector::Zero(), 0.01);
  }

  EXPECT_TRUE(matrices_near(eskf.get_state(), x0, 1e-12));
}

TEST(ErrorStateKalmanFilter, BodyVelocityIsRotatedByYaw) {
  StateVector x0 = StateVector::Zero();
  x0(5) = kPi / 2.0;
  x0(6) = 1.0;

  ErrorStateKalmanFilter eskf(x0, default_P0());
  eskf.predict(ControlVector::Zero(), 1.0);

  EXPECT_NEAR(eskf.get_state()(0), 0.0, 1e-12);
  EXPECT_NEAR(eskf.get_state()(1), 1.0, 1e-12);
}

TEST(ErrorStateKalmanFilter, PredictMatchesMotionModelForSmallStep) {
  // The quaternion integration and the euler angle integration of the EKF
  // model agree up to second order in dt; position and velocity are equal.
  ErrorStateKalmanFilter eskf(sample_state(), default_P0());
  eskf.predict(sample_input(), 0.01);

  const StateVector expected =
      motion_model::propagate(sample_state(), sample_input(), 0.01);

  EXPECT_TRUE(matrices_near(eskf.get_state().head<3>(), expected.head<3>(), 1e-12));
  EXPECT_TRUE(matrices_near(eskf.get_state().tail<3>(), expected.tail<3>(), 1e-12));
  EXPECT_TRUE(matrices_near(eskf.get_state().segment<3>(3), expected.segment<3>(3), 1e-5));
}

TEST(ErrorStateKalmanFilter, YawRateIntegratesExactly) {
  ErrorStateKalmanFilter eskf(StateVector::Zero(), default_P0());

  ControlVector u = ControlVector::Zero();
  u(5) = 0.3;
  for (int k = 0; k < 100; ++k) {
    eskf.predict(u, 0.01);
  }

  EXPECT_NEAR(eskf.get_state()(5), 0.3, 1e-12);
}

TEST(ErrorStateKalmanFilter, YawWrapsAroundPi) {
  StateVector x0 = StateVector::Zero();
  x0(5) = 3.10;

  ErrorStateKalmanFilter eskf(x0, default_P0());

  ControlVector u = ControlVector::Zero();
  u(5) = 1.0;
  for (int k = 0; k < 10; ++k) {
    eskf.predict(u, 0.01);
  }

  EXPECT_NEAR(eskf.get_state()(5), 3.20 - 2.0 * kPi, 1e-12);
}

TEST(ErrorStateKalmanFilter, OrientationPassesThroughPitch90) {
  // Pitching up at 1 rad/s for 2 s passes pitch = 90°, where the euler angle
  // model of the EKF is singular. The quaternion keeps the exact rotation.
  ErrorStateKalmanFilter eskf(StateVector::Zero(), default_P0());

  ControlVector u = ControlVector::Zero();
  u(4) = 1.0;
  for (int k = 0; k < 200; ++k) {
    eskf.predict(u, 0.01);
  }

  const Eigen::Matrix3d expected =
      Eigen::AngleAxisd(2.0, Eigen::Vector3d::UnitY()).toRotationMatrix();

  EXPECT_TRUE(matrices_near(rotation_of(eskf.get_state()), expected, 1e-12));
  EXPECT_TRUE(matrices_near(eskf.get_orientation().toRotationMatrix(), expected, 1e-12));
  EXPECT_TRUE(is_valid_covariance(eskf.get_error_covariance()));
}

// ---------------------------------------------------------------------------
// Error state propagation
// ---------------------------------------------------------------------------

TEST(ErrorStateKalmanFilter, ErrorJacobianMatchesFiniteDifferences) {
  // P1 = F P0 F^T + Q dt. With an error covariance P0 = e_j e_j^T,
  // P1 - Q dt = F_j F_j^T where F_j is column j of the error state Jacobian.
  // F_j is computed numerically by propagating two filters whose initial
  // states differ by +-h along the error direction j.
  const StateVector x0 = sample_state();
  const ControlVector u = sample_input();
  constexpr double dt = 0.1;
  constexpr double h = 1e-6;

  ErrorStateKalmanFilter zero(x0, StateCovariance::Zero());
  zero.predict(u, dt);
  const StateCovariance Qdt = zero.get_error_covariance();

  const StateCovariance T = euler_jacobian(x0);

  for (int j = 0; j < 9; ++j) {
    const StateVector e = StateVector::Unit(j);

    ErrorStateKalmanFilter plus(apply_error(x0, h * e), StateCovariance::Zero());
    ErrorStateKalmanFilter minus(apply_error(x0, -h * e), StateCovariance::Zero());
    plus.predict(u, dt);
    minus.predict(u, dt);
    const StateVector F_j = error_between(minus, plus) / (2.0 * h);

    ErrorStateKalmanFilter eskf(x0, T * e * e.transpose() * T.transpose());
    eskf.predict(u, dt);

    EXPECT_TRUE(matrices_near(eskf.get_error_covariance() - Qdt,
                              F_j * F_j.transpose(), 1e-7))
        << "Jacobian column " << j;
  }
}

TEST(ErrorStateKalmanFilter, CloseToEkfForSmallStep) {
  // Both filters linearize the same kinematics in different orientation
  // parameterizations, so the propagated euler angle covariances agree to
  // first order. The process noise differs by design: the ESKF adds Q to the
  // rotation vector (E * Q * E^T in euler angles), the EKF to the euler
  // angles, so it is compared separately.
  constexpr double dt = 0.01;

  ErrorStateKalmanFilter eskf(sample_state(), correlated_P0());
  ExtendedKalmanFilter ekf(sample_state(), correlated_P0());
  ErrorStateKalmanFilter eskf_noise(sample_state(), StateCovariance::Zero());
  ExtendedKalmanFilter ekf_noise(sample_state(), StateCovariance::Zero());

  eskf.predict(sample_input(), dt);
  ekf.predict(sample_input(), dt);
  eskf_noise.predict(sample_input(), dt);
  ekf_noise.predict(sample_input(), dt);

  EXPECT_TRUE(matrices_near(eskf.get_state(), ekf.get_state(), 1e-5));
  EXPECT_TRUE(matrices_near(eskf.get_covariance() - eskf_noise.get_covariance(),
                            ekf.get_covariance() - ekf_noise.get_covariance(), 1e-5));

  // process noise: E * Q * E^T * dt for the orientation
  StateCovariance Q = StateCovariance::Zero();
  Q.diagonal() << 0.1, 0.1, 0.1, 0.05, 0.05, 0.05, 1.0, 1.0, 1.0;
  const StateCovariance T = euler_jacobian(eskf.get_state());
  EXPECT_TRUE(matrices_near(eskf_noise.get_covariance(), T * Q * T.transpose() * dt, 1e-12));
}

// ---------------------------------------------------------------------------
// Update, injection and reset
// ---------------------------------------------------------------------------

TEST(ErrorStateKalmanFilter, UpdateMatchesTextbookKalmanUpdate) {
  // Without position / orientation correlation the update does not change
  // the orientation (dtheta = 0), so it is the textbook update.
  StateCovariance P0 = correlated_P0();
  P0(1, 5) = P0(5, 1) = 0.0;

  MeasurementVector y;
  y << 1.5, -1.0, 0.0;

  ErrorStateKalmanFilter eskf(sample_state(), P0);
  eskf.update(y);

  StateVector x = sample_state();
  StateCovariance P = P0;
  reference_kf_update(x, P, y, default_R());

  EXPECT_TRUE(matrices_near(eskf.get_state(), x, 1e-12));
  EXPECT_TRUE(matrices_near(eskf.get_covariance(), P, 1e-12));
}

TEST(ErrorStateKalmanFilter, OrientationCorrectionMatchesTextbookToFirstOrder) {
  // The y / yaw correlation corrects the orientation. The ESKF injects it as a
  // rotation (q * Exp(dtheta)) instead of adding it to the euler angles.
  MeasurementVector y;
  y << 1.5, -1.0, 0.0;

  ErrorStateKalmanFilter eskf(sample_state(), correlated_P0());
  eskf.update(y);

  StateVector x = sample_state();
  StateCovariance P = correlated_P0();
  reference_kf_update(x, P, y, default_R());

  // the correction itself is clearly visible ...
  ASSERT_GT(std::abs(x(5) - sample_state()(5)), 1e-2);

  // ... and matches the additive one up to second order terms
  EXPECT_TRUE(matrices_near(eskf.get_state(), x, 1e-3));
  EXPECT_TRUE(matrices_near(eskf.get_covariance(), P, 1e-3));
}

TEST(ErrorStateKalmanFilter, DefaultMeasurementCovarianceIsUsed) {
  MeasurementVector y;
  y << 1.5, -1.0, 0.0;

  ErrorStateKalmanFilter with_default(sample_state(), correlated_P0());
  ErrorStateKalmanFilter with_explicit(sample_state(), correlated_P0());

  with_default.update(y);
  with_explicit.update(y, default_R());

  EXPECT_TRUE(matrices_near(with_default.get_state(), with_explicit.get_state(), 0.0));
  EXPECT_TRUE(matrices_near(with_default.get_error_covariance(),
                            with_explicit.get_error_covariance(), 0.0));
}

TEST(ErrorStateKalmanFilter, AccurateMeasurementSnapsToMeasurement) {
  MeasurementVector y;
  y << 1.5, -1.0, 0.0;

  ErrorStateKalmanFilter eskf(sample_state(), correlated_P0());
  eskf.update(y, MeasurementCovariance::Identity() * 1e-12);

  EXPECT_TRUE(matrices_near(eskf.get_state().head<3>(), y, 1e-9));
  EXPECT_TRUE(is_valid_covariance(eskf.get_error_covariance()));
}

// ---------------------------------------------------------------------------
// Filter behaviour over time
// ---------------------------------------------------------------------------

TEST(ErrorStateKalmanFilter, CovarianceStaysValidWhileTracking) {
  ErrorStateKalmanFilter eskf(StateVector::Zero(), default_P0());

  track_curve(eskf, 30.0, [&eskf](const msf_localization_core::Filter &f) {
    ASSERT_TRUE(is_valid_covariance(f.get_covariance()));
    ASSERT_TRUE(is_valid_covariance(eskf.get_error_covariance()));
    ASSERT_NEAR(eskf.get_orientation().norm(), 1.0, 1e-12);
  });
}

TEST(ErrorStateKalmanFilter, TracksCurvedTrajectory) {
  ErrorStateKalmanFilter eskf(StateVector::Zero(), default_P0());

  const TrackingResult result = track_curve(eskf, 30.0);

  EXPECT_LT(result.position_error, 0.05);
  EXPECT_LT(result.velocity_error, 0.05);
  EXPECT_LT(result.yaw_error, 0.01);
}

TEST(ErrorStateKalmanFilter, TracksAcrossYawPi) {
  // 40 s at 0.1 rad/s: yaw crosses +pi at t = 31.4 s
  ErrorStateKalmanFilter eskf(StateVector::Zero(), default_P0());

  const TrackingResult result =
      track_curve(eskf, 40.0, [](const msf_localization_core::Filter &f) {
        const StateVector x = f.get_state();
        ASSERT_TRUE(x.allFinite());
        for (int i = 3; i < 6; ++i) {
          ASSERT_LE(std::abs(x(i)), kPi + 1e-12) << "angle " << i << " not wrapped";
        }
      });

  EXPECT_LT(result.position_error, 0.05);
  EXPECT_LT(result.yaw_error, 0.01);
}

TEST(ErrorStateKalmanFilter, RecoversFromWrongInitialPosition) {
  StateVector x0 = StateVector::Zero();
  x0.head<2>() << 20.0, -20.0;

  StateCovariance P0 = default_P0();
  P0.diagonal().head<3>().setConstant(400.0);

  ErrorStateKalmanFilter eskf(x0, P0);
  const TrackingResult result = track_curve(eskf, 30.0);

  EXPECT_LT(result.position_error, 1.0);
}
