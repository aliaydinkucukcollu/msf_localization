#include <cmath>
#include <stdexcept>

#include <gtest/gtest.h>

#include "filters/ekf.hpp"
#include "filters/motion_model.hpp"
#include "filters/ukf.hpp"
#include "test_helpers.hpp"

using msf_localization_core::ExtendedKalmanFilter;
using msf_localization_core::UnscentedKalmanFilter;
namespace motion_model = msf_localization_core::motion_model;
using namespace msf_test;

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------

TEST(UnscentedKalmanFilter, StartsAtInitialStateAndCovariance) {
  const UnscentedKalmanFilter ukf(sample_state(), correlated_P0());

  EXPECT_TRUE(matrices_near(ukf.get_state(), sample_state(), 0.0));
  EXPECT_TRUE(matrices_near(ukf.get_covariance(), correlated_P0(), 0.0));
}

TEST(UnscentedKalmanFilter, RejectsInvalidSigmaPointParameters) {
  // alpha must be positive
  EXPECT_THROW(UnscentedKalmanFilter(sample_state(), default_P0(), 0.0),
               std::invalid_argument);

  // n + lambda = alpha^2 * (n + kappa) must be positive (n = 9)
  EXPECT_THROW(UnscentedKalmanFilter(sample_state(), default_P0(), 1.0, 2.0, -9.0),
               std::invalid_argument);

  EXPECT_NO_THROW(UnscentedKalmanFilter(sample_state(), default_P0(), 0.5, 2.0, 0.0));
}

// ---------------------------------------------------------------------------
// Prediction
// ---------------------------------------------------------------------------

TEST(UnscentedKalmanFilter, StaysAtRestWithoutInput) {
  StateVector x0 = StateVector::Zero();
  x0.head<3>() << 3.0, -1.0, 2.0;

  UnscentedKalmanFilter ukf(x0, default_P0());
  for (int k = 0; k < 100; ++k) {
    ukf.predict(ControlVector::Zero(), 0.01);
  }

  EXPECT_TRUE(matrices_near(ukf.get_state(), x0, 1e-9));
}

TEST(UnscentedKalmanFilter, MatchesEkfWhenModelIsLinear) {
  // Without orientation uncertainty the motion model is linear in the
  // remaining states, so the unscented transform is exact and must give the
  // same result as the EKF.
  StateCovariance P0 = correlated_P0();
  P0.row(3).setZero();
  P0.row(4).setZero();
  P0.row(5).setZero();
  P0.col(3).setZero();
  P0.col(4).setZero();
  P0.col(5).setZero();
  P0.diagonal().segment<3>(3).setConstant(1e-12); // keep P positive definite

  UnscentedKalmanFilter ukf(sample_state(), P0);
  ExtendedKalmanFilter ekf(sample_state(), P0);

  ukf.predict(sample_input(), 0.1);
  ekf.predict(sample_input(), 0.1);

  EXPECT_TRUE(matrices_near(ukf.get_state(), ekf.get_state(), 1e-9));
  EXPECT_TRUE(matrices_near(ukf.get_covariance(), ekf.get_covariance(), 1e-9));
}

TEST(UnscentedKalmanFilter, CloseToEkfForSmallUncertainty) {
  const StateCovariance P0 = correlated_P0() * 1e-4;

  UnscentedKalmanFilter ukf(sample_state(), P0);
  ExtendedKalmanFilter ekf(sample_state(), P0);

  ukf.predict(sample_input(), 0.01);
  ekf.predict(sample_input(), 0.01);

  EXPECT_TRUE(matrices_near(ukf.get_state(), ekf.get_state(), 1e-6));
  EXPECT_TRUE(matrices_near(ukf.get_covariance(), ekf.get_covariance(), 1e-8));
}

TEST(UnscentedKalmanFilter, MeanFollowsMotionModelForSmallUncertainty) {
  UnscentedKalmanFilter ukf(sample_state(), correlated_P0() * 1e-8);
  ukf.predict(sample_input(), 0.1);

  EXPECT_TRUE(matrices_near(
      ukf.get_state(),
      motion_model::propagate(sample_state(), sample_input(), 0.1), 1e-7));
}

// ---------------------------------------------------------------------------
// Angles
// ---------------------------------------------------------------------------

TEST(UnscentedKalmanFilter, CircularMeanKeepsYawNearPi) {
  // Sigma points of yaw = 3.13 +- 0.95 rad cross +-pi. A plain average of the
  // wrapped values would move the mean far away from pi.
  StateVector x0 = StateVector::Zero();
  x0(5) = 3.13;

  StateCovariance P0 = StateCovariance::Identity() * 1e-12;
  P0(5, 5) = 0.1;

  UnscentedKalmanFilter ukf(x0, P0);
  ukf.predict(ControlVector::Zero(), 0.01);

  EXPECT_NEAR(motion_model::wrap_angle(ukf.get_state()(5) - 3.13), 0.0, 1e-9);

  // yaw variance only grows by the process noise (0.05 rad^2/s * dt)
  EXPECT_NEAR(ukf.get_covariance()(5, 5), 0.1 + 0.05 * 0.01, 1e-9);
}

TEST(UnscentedKalmanFilter, YawWrapsAroundPi) {
  StateVector x0 = StateVector::Zero();
  x0(5) = 3.10;

  StateCovariance P0 = StateCovariance::Identity() * 1e-12;
  P0(5, 5) = 0.1;

  UnscentedKalmanFilter ukf(x0, P0);

  ControlVector u = ControlVector::Zero();
  u(5) = 1.0;
  for (int k = 0; k < 10; ++k) {
    ukf.predict(u, 0.01);
  }

  // The process noise adds roll / pitch variance on every step and the yaw
  // rate depends on cos(roll) / cos(pitch), so the unscented mean picks up a
  // small second order shift (~1e-6) compared to the noise-free propagation.
  EXPECT_NEAR(ukf.get_state()(5), 3.20 - 2.0 * kPi, 1e-5);
  EXPECT_NEAR(ukf.get_covariance()(5, 5), 0.1 + 0.05 * 0.1, 1e-6);
}

// ---------------------------------------------------------------------------
// Update
// ---------------------------------------------------------------------------

TEST(UnscentedKalmanFilter, UpdateMatchesTextbookKalmanUpdate) {
  // the GNSS measurement is linear, so the unscented update is exact
  MeasurementVector y;
  y << 1.5, -1.0, 0.0;

  UnscentedKalmanFilter ukf(sample_state(), correlated_P0());
  ukf.update(y);

  StateVector x = sample_state();
  StateCovariance P = correlated_P0();
  reference_kf_update(x, P, y, default_R());

  EXPECT_TRUE(matrices_near(ukf.get_state(), x, 1e-12));
  EXPECT_TRUE(matrices_near(ukf.get_covariance(), P, 1e-12));
}

TEST(UnscentedKalmanFilter, DefaultMeasurementCovarianceIsUsed) {
  MeasurementVector y;
  y << 1.5, -1.0, 0.0;

  UnscentedKalmanFilter with_default(sample_state(), correlated_P0());
  UnscentedKalmanFilter with_explicit(sample_state(), correlated_P0());

  with_default.update(y);
  with_explicit.update(y, default_R());

  EXPECT_TRUE(matrices_near(with_default.get_state(), with_explicit.get_state(), 0.0));
  EXPECT_TRUE(matrices_near(with_default.get_covariance(),
                            with_explicit.get_covariance(), 0.0));
}

// ---------------------------------------------------------------------------
// Robustness
// ---------------------------------------------------------------------------

TEST(UnscentedKalmanFilter, HandlesSingularCovariance) {
  // P0 = 0 is not positive definite: the Cholesky factorization fails and the
  // filter must fall back to a small jitter instead of producing NaNs.
  UnscentedKalmanFilter ukf(sample_state(), StateCovariance::Zero());
  ukf.predict(sample_input(), 0.1);

  EXPECT_TRUE(ukf.get_state().allFinite());
  EXPECT_TRUE(ukf.get_covariance().allFinite());
  EXPECT_TRUE(matrices_near(
      ukf.get_state(),
      motion_model::propagate(sample_state(), sample_input(), 0.1), 1e-6));

  MeasurementVector y;
  y << 1.5, -1.0, 0.0;
  ukf.update(y);
  EXPECT_TRUE(ukf.get_state().allFinite());
  EXPECT_TRUE(is_valid_covariance(ukf.get_covariance()));
}

// ---------------------------------------------------------------------------
// Filter behaviour over time
// ---------------------------------------------------------------------------

TEST(UnscentedKalmanFilter, CovarianceStaysValidWhileTracking) {
  UnscentedKalmanFilter ukf(StateVector::Zero(), default_P0());

  track_curve(ukf, 30.0, [](const msf_localization_core::Filter &f) {
    ASSERT_TRUE(is_valid_covariance(f.get_covariance()));
  });
}

// Unlike the EKF, the UKF does not reproduce the noise-free trajectory exactly:
// with the default attitude process noise (0.05 rad^2/s) roll and pitch keep a
// variance of ~0.3 rad^2 because GNSS position barely observes them. Under
// that uncertainty the expected forward displacement is ~(1 - sigma^2 / 2) of
// the nominal one, which the unscented transform models (independent of
// alpha). The estimated speed / yaw therefore settle away from the noise-free
// truth (yaw and body velocity are unobservable together once the body
// acceleration is zero), while the GNSS updates keep the position on track.
// These tests check the guarantees of the filter: bounded position error and
// a consistent state / covariance.

TEST(UnscentedKalmanFilter, TracksCurvedTrajectory) {
  UnscentedKalmanFilter ukf(StateVector::Zero(), default_P0());

  const TrackingResult result = track_curve(ukf, 30.0);

  EXPECT_LT(result.position_error, 0.25);
}

TEST(UnscentedKalmanFilter, TracksAcrossYawPi) {
  // 40 s at 0.1 rad/s: yaw crosses +pi at t = 31.4 s
  UnscentedKalmanFilter ukf(StateVector::Zero(), default_P0());

  const TrackingResult result =
      track_curve(ukf, 40.0, [](const msf_localization_core::Filter &f) {
        const StateVector x = f.get_state();
        ASSERT_TRUE(x.allFinite());
        for (int i = 3; i < 6; ++i) {
          ASSERT_LE(std::abs(x(i)), kPi + 1e-12) << "angle " << i << " not wrapped";
        }
        ASSERT_TRUE(is_valid_covariance(f.get_covariance()));
      });

  EXPECT_LT(result.position_error, 0.25);
}

TEST(UnscentedKalmanFilter, RecoversFromWrongInitialPosition) {
  StateVector x0 = StateVector::Zero();
  x0.head<2>() << 20.0, -20.0;

  StateCovariance P0 = default_P0();
  P0.diagonal().head<3>().setConstant(400.0);

  UnscentedKalmanFilter ukf(x0, P0);
  const TrackingResult result = track_curve(ukf, 30.0);

  EXPECT_LT(result.position_error, 1.0);
}
