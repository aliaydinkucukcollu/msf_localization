#pragma once

#include <algorithm>
#include <cmath>

#include <Eigen/Dense>
#include <gtest/gtest.h>

#include "filters/filter.hpp"
#include "filters/motion_model.hpp"

namespace msf_test {

using msf_localization_core::Filter;
using StateVector = Filter::StateVector;
using ControlVector = Filter::ControlVector;
using MeasurementVector = Filter::MeasurementVector;
using StateCovariance = Filter::StateCovarianceMatrix;
using MeasurementCovariance = Filter::MeasurementCovarianceMatrix;

constexpr double kPi = 3.14159265358979323846;

/// Default measurement covariance of all filters: R = diag(2, 2, 4)
inline MeasurementCovariance default_R() {
  MeasurementCovariance R = MeasurementCovariance::Zero();
  R.diagonal() << 2.0, 2.0, 4.0;
  return R;
}

/// Initial covariance used by the ROS 2 node
inline StateCovariance default_P0() {
  StateCovariance P = StateCovariance::Zero();
  P.diagonal() << 1.0, 1.0, 1.0, 0.1, 0.1, 0.1, 0.5, 0.5, 0.5;
  return P;
}

/// A non-trivial state away from the angle singularities
inline StateVector sample_state() {
  StateVector x;
  x << 1.0, -2.0, 0.5, 0.2, -0.3, 0.7, 2.0, 0.4, -0.1;
  return x;
}

/// A non-trivial IMU input
inline ControlVector sample_input() {
  ControlVector u;
  u << 0.5, -0.2, 0.1, 0.05, -0.08, 0.3;
  return u;
}

/// A symmetric positive definite covariance with correlations
inline StateCovariance correlated_P0() {
  StateCovariance P = default_P0();
  P(0, 6) = P(6, 0) = 0.2;  // x - vx
  P(1, 5) = P(5, 1) = -0.05; // y - yaw
  P(2, 8) = P(8, 2) = 0.1;  // z - vz
  return P;
}

/**
 * @brief Checks that two matrices have the same size and max |a - b| <= tol.
 */
template <typename A, typename B>
::testing::AssertionResult matrices_near(const Eigen::MatrixBase<A> &a,
                                         const Eigen::MatrixBase<B> &b,
                                         const double tol) {
  if (a.rows() != b.rows() || a.cols() != b.cols()) {
    return ::testing::AssertionFailure() << "size mismatch";
  }
  const double err = (a - b).cwiseAbs().maxCoeff();
  if (err <= tol) {
    return ::testing::AssertionSuccess();
  }
  return ::testing::AssertionFailure()
         << "max |a - b| = " << err << " > " << tol << "\na:\n"
         << a << "\nb:\n"
         << b;
}

/**
 * @brief Checks that P is finite, symmetric and positive definite.
 */
inline ::testing::AssertionResult is_valid_covariance(const StateCovariance &P) {
  if (!P.allFinite()) {
    return ::testing::AssertionFailure() << "P is not finite:\n" << P;
  }
  const double asym = (P - P.transpose()).cwiseAbs().maxCoeff();
  if (asym > 1e-9 * std::max(1.0, P.cwiseAbs().maxCoeff())) {
    return ::testing::AssertionFailure() << "P is not symmetric (" << asym << ")";
  }
  const Eigen::LLT<StateCovariance> llt(P);
  if (llt.info() != Eigen::Success) {
    return ::testing::AssertionFailure() << "P is not positive definite:\n" << P;
  }
  return ::testing::AssertionSuccess();
}

/**
 * @brief Textbook linear Kalman update with H = [I 0 0], used as reference.
 */
inline void reference_kf_update(StateVector &x, StateCovariance &P,
                                const MeasurementVector &y,
                                const MeasurementCovariance &R) {
  Eigen::Matrix<double, 3, 9> H = Eigen::Matrix<double, 3, 9>::Zero();
  H.leftCols<3>().setIdentity();

  const MeasurementCovariance S = H * P * H.transpose() + R;
  const Eigen::Matrix<double, 9, 3> K = P * H.transpose() * S.inverse();

  x = x + K * (y - H * x);
  P = (StateCovariance::Identity() - K * H) * P;
}

/**
 * @brief Central finite-difference Jacobian of the nonlinear motion model.
 */
inline StateCovariance numerical_jacobian(const StateVector &x,
                                          const ControlVector &u,
                                          const double dt) {
  constexpr double h = 1e-6;
  StateCovariance J;
  for (int j = 0; j < 9; ++j) {
    StateVector xp = x, xm = x;
    xp(j) += h;
    xm(j) -= h;
    StateVector diff = msf_localization_core::motion_model::propagate(xp, u, dt) -
                       msf_localization_core::motion_model::propagate(xm, u, dt);
    for (int k = 3; k <= 5; ++k) {
      diff(k) = msf_localization_core::motion_model::wrap_angle(diff(k));
    }
    J.col(j) = diff / (2.0 * h);
  }
  return J;
}

/// Final errors of a tracking run
struct TrackingResult {
  double position_error; // [m]
  double velocity_error; // map frame velocity R * v_body [m/s]
  double yaw_error;      // [rad]
};

/**
 * @brief Runs the demo scenario on a filter that uses the nonlinear motion
 * model (EKF, UKF): flat ground, forward acceleration for 5 s, constant yaw
 * rate, 100 Hz IMU and noise-free 1 Hz GNSS.
 *
 * @param check called with the filter after every GNSS update
 */
template <typename Check>
TrackingResult track_curve(Filter &filter, const double duration, Check check) {
  constexpr double dt = 0.01;
  const int steps = static_cast<int>(duration / dt);

  double x = 0.0, y = 0.0, yaw = 0.0, v = 0.0;

  for (int k = 1; k <= steps; ++k) {
    const double t = k * dt;
    const double ax = (t <= 5.0) ? 0.5 : 0.0;
    const double wz = 0.1;

    ControlVector u;
    u << ax, 0.0, 0.0, 0.0, 0.0, wz;

    x += std::cos(yaw) * (v * dt + 0.5 * ax * dt * dt);
    y += std::sin(yaw) * (v * dt + 0.5 * ax * dt * dt);
    yaw += wz * dt;
    v += ax * dt;

    filter.predict(u, dt);

    if (k % 100 == 0) {
      MeasurementVector z;
      z << x, y, 0.0;
      filter.update(z);
      check(filter);
    }
  }

  namespace mm = msf_localization_core::motion_model;
  const StateVector est = filter.get_state();
  const Eigen::Vector3d v_map_est =
      mm::rotation(est(3), est(4), est(5)) * est.segment<3>(6);
  const Eigen::Vector3d v_map_true(v * std::cos(yaw), v * std::sin(yaw), 0.0);

  return {std::hypot(est(0) - x, est(1) - y), (v_map_est - v_map_true).norm(),
          std::abs(mm::wrap_angle(est(5) - yaw))};
}

inline TrackingResult track_curve(Filter &filter, const double duration) {
  return track_curve(filter, duration, [](const Filter &) {});
}

} // namespace msf_test
