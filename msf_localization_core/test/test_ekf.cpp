#include <cmath>

#include <gtest/gtest.h>

#include "filters/ekf.hpp"
#include "filters/motion_model.hpp"
#include "test_helpers.hpp"

using msf_localization_core::ExtendedKalmanFilter;
namespace motion_model = msf_localization_core::motion_model;
using namespace msf_test;

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------

TEST(ExtendedKalmanFilter, StartsAtInitialStateAndCovariance) {
  const ExtendedKalmanFilter ekf(sample_state(), correlated_P0());

  EXPECT_TRUE(matrices_near(ekf.get_state(), sample_state(), 0.0));
  EXPECT_TRUE(matrices_near(ekf.get_covariance(), correlated_P0(), 0.0));
}

// ---------------------------------------------------------------------------
// Prediction: state
// ---------------------------------------------------------------------------

TEST(ExtendedKalmanFilter, PredictFollowsNonlinearMotionModel) {
  ExtendedKalmanFilter ekf(sample_state(), correlated_P0());
  ekf.predict(sample_input(), 0.1);

  EXPECT_TRUE(matrices_near(
      ekf.get_state(),
      motion_model::propagate(sample_state(), sample_input(), 0.1), 1e-12));
}

TEST(ExtendedKalmanFilter, StaysAtRestWithoutInput) {
  StateVector x0 = StateVector::Zero();
  x0.head<3>() << 3.0, -1.0, 2.0;

  ExtendedKalmanFilter ekf(x0, default_P0());
  for (int k = 0; k < 100; ++k) {
    ekf.predict(ControlVector::Zero(), 0.01);
  }

  EXPECT_TRUE(matrices_near(ekf.get_state(), x0, 1e-12));
}

TEST(ExtendedKalmanFilter, BodyVelocityIsRotatedByYaw) {
  // heading north (yaw = 90 deg), moving forward at 1 m/s in the body frame
  StateVector x0 = StateVector::Zero();
  x0(5) = kPi / 2.0;
  x0(6) = 1.0;

  ExtendedKalmanFilter ekf(x0, default_P0());
  ekf.predict(ControlVector::Zero(), 1.0);

  const StateVector x = ekf.get_state();
  EXPECT_NEAR(x(0), 0.0, 1e-12); // east
  EXPECT_NEAR(x(1), 1.0, 1e-12); // north
  EXPECT_NEAR(x(2), 0.0, 1e-12);
  EXPECT_NEAR(x(6), 1.0, 1e-12); // body-frame velocity is unchanged
}

TEST(ExtendedKalmanFilter, BodyVelocityIsRotatedByPitch) {
  // nose up 90 deg: forward body velocity points up
  StateVector x0 = StateVector::Zero();
  x0(4) = kPi / 2.0 - 1e-9; // just below the euler singularity
  x0(6) = 1.0;

  ExtendedKalmanFilter ekf(x0, default_P0());
  ekf.predict(ControlVector::Zero(), 1.0);

  EXPECT_NEAR(ekf.get_state()(0), 0.0, 1e-6);
  EXPECT_NEAR(ekf.get_state()(2), -1.0, 1e-6); // ZYX: +pitch rotates x towards -z
}

TEST(ExtendedKalmanFilter, AccelerationIntegratesVelocityAndPosition) {
  ExtendedKalmanFilter ekf(StateVector::Zero(), default_P0());

  ControlVector u = ControlVector::Zero();
  u(0) = 2.0;
  ekf.predict(u, 0.5);

  EXPECT_NEAR(ekf.get_state()(0), 0.25, 1e-12); // a dt^2 / 2
  EXPECT_NEAR(ekf.get_state()(6), 1.0, 1e-12);  // a dt
}

TEST(ExtendedKalmanFilter, YawRateIntegratesYaw) {
  ExtendedKalmanFilter ekf(StateVector::Zero(), default_P0());

  ControlVector u = ControlVector::Zero();
  u(5) = 0.5;
  for (int k = 0; k < 200; ++k) {
    ekf.predict(u, 0.01);
  }

  EXPECT_NEAR(ekf.get_state()(5), 1.0, 1e-12);
}

TEST(ExtendedKalmanFilter, YawWrapsAroundPi) {
  StateVector x0 = StateVector::Zero();
  x0(5) = 3.10;

  ExtendedKalmanFilter ekf(x0, default_P0());

  ControlVector u = ControlVector::Zero();
  u(5) = 1.0;
  for (int k = 0; k < 10; ++k) {
    ekf.predict(u, 0.01);
  }

  // 3.20 rad wraps to 3.20 - 2 pi
  EXPECT_NEAR(ekf.get_state()(5), 3.20 - 2.0 * kPi, 1e-12);
}

// ---------------------------------------------------------------------------
// Prediction: covariance and Jacobian
// ---------------------------------------------------------------------------

TEST(ExtendedKalmanFilter, JacobianMatchesFiniteDifferences) {
  // P1 = F P0 F^T + Q dt. With P0 = e_j e_j^T, P1 - Q dt = F_j F_j^T where
  // F_j is column j of the Jacobian, compared to a numerical Jacobian.
  const StateVector x0 = sample_state();
  const ControlVector u = sample_input();
  constexpr double dt = 0.1;

  ExtendedKalmanFilter zero(x0, StateCovariance::Zero());
  zero.predict(u, dt);
  const StateCovariance Qdt = zero.get_covariance();

  const StateCovariance F = numerical_jacobian(x0, u, dt);

  for (int j = 0; j < 9; ++j) {
    StateCovariance P0 = StateCovariance::Zero();
    P0(j, j) = 1.0;

    ExtendedKalmanFilter ekf(x0, P0);
    ekf.predict(u, dt);

    EXPECT_TRUE(matrices_near(ekf.get_covariance() - Qdt,
                              F.col(j) * F.col(j).transpose(), 1e-7))
        << "Jacobian column " << j;
  }
}

TEST(ExtendedKalmanFilter, JacobianMatchesFiniteDifferencesAtManyStates) {
  constexpr double dt = 0.05;

  for (int i = 0; i < 20; ++i) {
    // deterministic pseudo-random states, pitch kept away from +-90 deg
    StateVector x0 = StateVector::Random();
    x0.segment<3>(3) *= 1.2;
    x0.tail<3>() *= 5.0;
    const ControlVector u = ControlVector::Random() * 2.0;

    ExtendedKalmanFilter zero(x0, StateCovariance::Zero());
    zero.predict(u, dt);

    ExtendedKalmanFilter ekf(x0, StateCovariance::Identity());
    ekf.predict(u, dt);

    // P0 = I: P1 - Q dt = F F^T
    const StateCovariance F = numerical_jacobian(x0, u, dt);
    EXPECT_TRUE(matrices_near(ekf.get_covariance() - zero.get_covariance(),
                              F * F.transpose(), 1e-7))
        << "state " << i << ": " << x0.transpose();
  }
}

// ---------------------------------------------------------------------------
// Update
// ---------------------------------------------------------------------------

TEST(ExtendedKalmanFilter, UpdateMatchesTextbookKalmanUpdate) {
  MeasurementVector y;
  y << 1.5, -1.0, 0.0;

  ExtendedKalmanFilter ekf(sample_state(), correlated_P0());
  ekf.update(y);

  StateVector x = sample_state();
  StateCovariance P = correlated_P0();
  reference_kf_update(x, P, y, default_R());

  EXPECT_TRUE(matrices_near(ekf.get_state(), x, 1e-12));
  EXPECT_TRUE(matrices_near(ekf.get_covariance(), P, 1e-12));
}

TEST(ExtendedKalmanFilter, DefaultMeasurementCovarianceIsUsed) {
  MeasurementVector y;
  y << 1.5, -1.0, 0.0;

  ExtendedKalmanFilter with_default(sample_state(), correlated_P0());
  ExtendedKalmanFilter with_explicit(sample_state(), correlated_P0());

  with_default.update(y);
  with_explicit.update(y, default_R());

  EXPECT_TRUE(matrices_near(with_default.get_state(), with_explicit.get_state(), 0.0));
  EXPECT_TRUE(matrices_near(with_default.get_covariance(),
                            with_explicit.get_covariance(), 0.0));
}

TEST(ExtendedKalmanFilter, UpdateCorrectsCorrelatedStates) {
  // x and vx are correlated: a position correction must also change vx
  ExtendedKalmanFilter ekf(StateVector::Zero(), correlated_P0());

  MeasurementVector y;
  y << 1.0, 0.0, 0.0;
  ekf.update(y);

  EXPECT_GT(ekf.get_state()(0), 0.0);
  EXPECT_GT(ekf.get_state()(6), 0.0);
}

// ---------------------------------------------------------------------------
// Filter behaviour over time
// ---------------------------------------------------------------------------

TEST(ExtendedKalmanFilter, CovarianceStaysValidWhileTracking) {
  ExtendedKalmanFilter ekf(StateVector::Zero(), default_P0());

  track_curve(ekf, 30.0, [](const msf_localization_core::Filter &f) {
    ASSERT_TRUE(is_valid_covariance(f.get_covariance()));
  });
}

TEST(ExtendedKalmanFilter, TracksCurvedTrajectory) {
  ExtendedKalmanFilter ekf(StateVector::Zero(), default_P0());

  const TrackingResult result = track_curve(ekf, 30.0);

  EXPECT_LT(result.position_error, 0.05);
  EXPECT_LT(result.velocity_error, 0.05);
  EXPECT_LT(result.yaw_error, 0.01);
}

TEST(ExtendedKalmanFilter, RecoversFromWrongInitialPosition) {
  // start 20 m off with a large initial position uncertainty
  StateVector x0 = StateVector::Zero();
  x0.head<2>() << 20.0, -20.0;

  StateCovariance P0 = default_P0();
  P0.diagonal().head<3>().setConstant(400.0);

  ExtendedKalmanFilter ekf(x0, P0);
  const TrackingResult result = track_curve(ekf, 30.0);

  EXPECT_LT(result.position_error, 1.0);
}
