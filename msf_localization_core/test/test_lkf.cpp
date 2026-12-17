#include <gtest/gtest.h>

#include "filters/lkf.hpp"
#include "test_helpers.hpp"

using msf_localization_core::LinearKalmanFilter;
using namespace msf_test;

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------

TEST(LinearKalmanFilter, StartsAtInitialStateAndCovariance) {
  const LinearKalmanFilter lkf(sample_state(), correlated_P0());

  EXPECT_TRUE(matrices_near(lkf.get_state(), sample_state(), 0.0));
  EXPECT_TRUE(matrices_near(lkf.get_covariance(), correlated_P0(), 0.0));
}

// ---------------------------------------------------------------------------
// Prediction
// ---------------------------------------------------------------------------

TEST(LinearKalmanFilter, ConstantAccelerationFollowsKinematics) {
  LinearKalmanFilter lkf(StateVector::Zero(), default_P0());

  ControlVector u;
  u << 1.0, -0.5, 0.2, 0.0, 0.0, 0.0;

  constexpr double dt = 0.01;
  for (int k = 0; k < 100; ++k) {
    lkf.predict(u, dt);
  }

  // after t = 1 s: p = a t^2 / 2, v = a t (exact for constant acceleration)
  const StateVector x = lkf.get_state();
  EXPECT_TRUE(matrices_near(x.head<3>(), 0.5 * u.head<3>(), 1e-9));
  EXPECT_TRUE(matrices_near(x.tail<3>(), u.head<3>(), 1e-9));
}

TEST(LinearKalmanFilter, ConstantVelocityMovesPosition) {
  StateVector x0 = StateVector::Zero();
  x0.tail<3>() << 2.0, -1.0, 0.5;

  LinearKalmanFilter lkf(x0, default_P0());
  lkf.predict(ControlVector::Zero(), 2.0);

  const StateVector x = lkf.get_state();
  EXPECT_TRUE(matrices_near(x.head<3>(), 2.0 * x0.tail<3>(), 1e-12));
  EXPECT_TRUE(matrices_near(x.tail<3>(), x0.tail<3>(), 1e-12));
}

TEST(LinearKalmanFilter, AngularRateIntegratesOrientation) {
  LinearKalmanFilter lkf(StateVector::Zero(), default_P0());

  ControlVector u;
  u << 0.0, 0.0, 0.0, 0.1, -0.2, 0.3;

  for (int k = 0; k < 100; ++k) {
    lkf.predict(u, 0.01);
  }

  EXPECT_TRUE(matrices_near(lkf.get_state().segment<3>(3), u.tail<3>(), 1e-12));
}

TEST(LinearKalmanFilter, PredictedCovarianceMatchesModel) {
  constexpr double dt = 0.1;

  // Q * dt: prediction from a zero initial covariance
  LinearKalmanFilter zero(sample_state(), StateCovariance::Zero());
  zero.predict(sample_input(), dt);
  const StateCovariance Qdt = zero.get_covariance();

  // A = [I 0 I*dt; 0 I 0; 0 0 I]
  StateCovariance A = StateCovariance::Identity();
  A.block<3, 3>(0, 6) = Eigen::Matrix3d::Identity() * dt;

  LinearKalmanFilter lkf(sample_state(), correlated_P0());
  lkf.predict(sample_input(), dt);

  const StateCovariance expected = A * correlated_P0() * A.transpose() + Qdt;
  EXPECT_TRUE(matrices_near(lkf.get_covariance(), expected, 1e-12));
}

TEST(LinearKalmanFilter, ProcessNoiseScalesWithTimeStep) {
  LinearKalmanFilter short_step(StateVector::Zero(), StateCovariance::Zero());
  LinearKalmanFilter long_step(StateVector::Zero(), StateCovariance::Zero());

  short_step.predict(ControlVector::Zero(), 0.1);
  long_step.predict(ControlVector::Zero(), 0.2);

  // with P0 = 0: P = A * 0 * A^T + Q * dt = Q * dt
  EXPECT_TRUE(matrices_near(long_step.get_covariance(),
                            2.0 * short_step.get_covariance(), 1e-12));
  EXPECT_GT(short_step.get_covariance().trace(), 0.0);
}

// ---------------------------------------------------------------------------
// Update
// ---------------------------------------------------------------------------

TEST(LinearKalmanFilter, UpdateMatchesTextbookKalmanUpdate) {
  MeasurementVector y;
  y << 1.5, -1.0, 0.0;

  LinearKalmanFilter lkf(sample_state(), correlated_P0());
  lkf.update(y);

  StateVector x = sample_state();
  StateCovariance P = correlated_P0();
  reference_kf_update(x, P, y, default_R());

  EXPECT_TRUE(matrices_near(lkf.get_state(), x, 1e-12));
  EXPECT_TRUE(matrices_near(lkf.get_covariance(), P, 1e-12));
}

TEST(LinearKalmanFilter, DefaultMeasurementCovarianceIsUsed) {
  MeasurementVector y;
  y << 1.5, -1.0, 0.0;

  LinearKalmanFilter with_default(sample_state(), correlated_P0());
  LinearKalmanFilter with_explicit(sample_state(), correlated_P0());

  with_default.update(y);
  with_explicit.update(y, default_R());

  EXPECT_TRUE(matrices_near(with_default.get_state(), with_explicit.get_state(), 0.0));
  EXPECT_TRUE(matrices_near(with_default.get_covariance(),
                            with_explicit.get_covariance(), 0.0));
}

TEST(LinearKalmanFilter, AccurateMeasurementSnapsToMeasurement) {
  MeasurementVector y;
  y << 10.0, -5.0, 2.0;

  LinearKalmanFilter lkf(StateVector::Zero(), default_P0());
  lkf.update(y, MeasurementCovariance::Identity() * 1e-12);

  EXPECT_TRUE(matrices_near(lkf.get_state().head<3>(), y, 1e-6));
}

TEST(LinearKalmanFilter, InaccurateMeasurementIsIgnored) {
  MeasurementVector y;
  y << 10.0, -5.0, 2.0;

  LinearKalmanFilter lkf(StateVector::Zero(), default_P0());
  lkf.update(y, MeasurementCovariance::Identity() * 1e12);

  EXPECT_TRUE(matrices_near(lkf.get_state(), StateVector::Zero(), 1e-9));
}

TEST(LinearKalmanFilter, UpdateReducesPositionUncertainty) {
  LinearKalmanFilter lkf(StateVector::Zero(), default_P0());
  const StateCovariance before = lkf.get_covariance();

  lkf.update(MeasurementVector::Zero());
  const StateCovariance after = lkf.get_covariance();

  for (int i = 0; i < 3; ++i) {
    EXPECT_LT(after(i, i), before(i, i)) << "position axis " << i;
  }
}

// ---------------------------------------------------------------------------
// Filter behaviour over time
// ---------------------------------------------------------------------------

TEST(LinearKalmanFilter, ConvergesToStaticPosition) {
  MeasurementVector y;
  y << 5.0, -3.0, 1.0;

  LinearKalmanFilter lkf(StateVector::Zero(), default_P0());

  for (int k = 0; k < 200; ++k) {
    lkf.predict(ControlVector::Zero(), 0.1);
    lkf.update(y);
    ASSERT_TRUE(is_valid_covariance(lkf.get_covariance())) << "step " << k;
  }

  EXPECT_TRUE(matrices_near(lkf.get_state().head<3>(), y, 1e-2));
  EXPECT_TRUE(matrices_near(lkf.get_state().tail<3>(), Eigen::Vector3d::Zero(), 1e-2));
}

TEST(LinearKalmanFilter, TracksAcceleratingTarget) {
  // ground truth follows the LKF model: map-frame acceleration
  LinearKalmanFilter lkf(StateVector::Zero(), default_P0());

  ControlVector u;
  u << 0.5, 0.3, 0.0, 0.0, 0.0, 0.0;

  constexpr double dt = 0.01;
  for (int k = 1; k <= 1000; ++k) {
    lkf.predict(u, dt);

    if (k % 100 == 0) {
      const double t = k * dt;
      MeasurementVector y;
      y << 0.25 * t * t, 0.15 * t * t, 0.0;
      lkf.update(y);
    }
  }

  // t = 10 s
  EXPECT_NEAR(lkf.get_state()(0), 25.0, 1e-6);
  EXPECT_NEAR(lkf.get_state()(1), 15.0, 1e-6);
  EXPECT_NEAR(lkf.get_state()(6), 5.0, 1e-6);
  EXPECT_NEAR(lkf.get_state()(7), 3.0, 1e-6);
  EXPECT_TRUE(is_valid_covariance(lkf.get_covariance()));
}
