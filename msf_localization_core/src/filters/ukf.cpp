#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include <Eigen/Cholesky>

#include "filters/filter.hpp"
#include "filters/motion_model.hpp"
#include "filters/ukf.hpp"

namespace msf_localization_core {

using motion_model::wrap_angle;

/**
 * @brief Constructor of Unscented Kalman Filter.
 *
 * Sigma point weights (scaled unscented transform, n = state size):
 *
 *   lambda = alpha^2 * (n + kappa) - n
 *   Wm_0 = lambda / (n + lambda)
 *   Wc_0 = lambda / (n + lambda) + (1 - alpha^2 + beta)
 *   Wm_i = Wc_i = 1 / (2 * (n + lambda)),  i = 1..2n
 */
UnscentedKalmanFilter::UnscentedKalmanFilter(const StateVector &x0,
                                             const StateCovarianceMatrix &P0,
                                             const double alpha,
                                             const double beta,
                                             const double kappa)
    : x_(x0), P_(P0),
      lambda_(alpha * alpha * (state_size_ + kappa) - state_size_),
      Wm_(Weights::Zero()), Wc_(Weights::Zero()),
      Q_(ProcessNoiseCovarianceMatrix::Zero()),
      K_(KalmanGainMatrix::Zero()),
      R_(MeasurementCovarianceMatrix::Zero()) {

  const double n_lambda = state_size_ + lambda_;

  if (alpha <= 0.0 || n_lambda <= 0.0) {
    throw std::invalid_argument(
        "UKF: alpha must be > 0 and n + lambda must be > 0");
  }

  Wm_.setConstant(0.5 / n_lambda);
  Wc_.setConstant(0.5 / n_lambda);
  Wm_(0) = lambda_ / n_lambda;
  Wc_(0) = lambda_ / n_lambda + (1.0 - alpha * alpha + beta);

  // Process noise per second, scaled by dt in predict()
  // (same tuning as the EKF).
  Q_.diagonal() << 0.1, 0.1, 0.1,    // position
                   0.05, 0.05, 0.05, // orientation
                   1.0, 1.0, 1.0;    // velocity

  R_.diagonal() << 2.0, 2.0, 4.0;

  std::cout << "\n\nUnscented Kalman Filter Initialized!\n\n";
}

/**
 * @brief Prediction step for Unscented Kalman Filter.
 *
 *   X_i = sigma points of (x_, P_)
 *   Y_i = f(X_i, u)
 *   x_  = sum Wm_i * Y_i
 *   P_  = sum Wc_i * (Y_i - x_)(Y_i - x_)^T + Q * dt
 */
void UnscentedKalmanFilter::predict(const ControlVector &u, const double dt) {
  const SigmaPoints X = generate_sigma_points();

  SigmaPoints Y;
  for (int i = 0; i < sigma_count_; ++i) {
    Y.col(i) = motion_model::propagate(X.col(i), u, dt);
  }

  x_ = state_mean(Y);

  P_ = Q_ * dt;
  for (int i = 0; i < sigma_count_; ++i) {
    const StateVector dx = state_residual(Y.col(i), x_);
    P_ += Wc_(i) * dx * dx.transpose();
  }

  // keep P symmetric against round-off
  P_ = 0.5 * (P_ + P_.transpose()).eval();
}

/**
 * @brief Update step for Unscented Kalman Filter with the default covariance.
 */
void UnscentedKalmanFilter::update(const MeasurementVector &y) {
  update(y, R_);
}

/**
 * @brief Update step for Unscented Kalman Filter.
 *
 *   X_i = sigma points of (x_, P_)
 *   Z_i = h(X_i)
 *   z   = sum Wm_i * Z_i
 *   S   = sum Wc_i * (Z_i - z)(Z_i - z)^T + R
 *   Pxz = sum Wc_i * (X_i - x_)(Z_i - z)^T
 *   K_  = Pxz * S^-1
 *   x_  = x_ + K_ * (y - z)
 *   P_  = P_ - K_ * S * K_^T
 */
void UnscentedKalmanFilter::update(const MeasurementVector &y,
                                   const MeasurementCovarianceMatrix &R) {
  const SigmaPoints X = generate_sigma_points();

  MeasurementSigmaPoints Z;
  for (int i = 0; i < sigma_count_; ++i) {
    Z.col(i) = measurement_function(X.col(i));
  }

  const MeasurementVector z = Z * Wm_;

  MeasurementCovarianceMatrix S = R;
  KalmanGainMatrix Pxz = KalmanGainMatrix::Zero();

  for (int i = 0; i < sigma_count_; ++i) {
    const MeasurementVector dz = Z.col(i) - z;
    const StateVector dx = state_residual(X.col(i), x_);

    S += Wc_(i) * dz * dz.transpose();
    Pxz += Wc_(i) * dx * dz.transpose();
  }

  K_ = Pxz * S.inverse();

  x_ = x_ + K_ * (y - z);

  x_(3) = wrap_angle(x_(3));
  x_(5) = wrap_angle(x_(5));

  P_ = P_ - K_ * S * K_.transpose();
  P_ = 0.5 * (P_ + P_.transpose()).eval();
}

UnscentedKalmanFilter::SigmaPoints
UnscentedKalmanFilter::generate_sigma_points() const {
  // matrix square root L of (n + lambda) * P, with L * L^T = (n + lambda) * P
  const StateCovarianceMatrix A = (state_size_ + lambda_) * P_;
  StateCovarianceMatrix L;

  Eigen::LLT<StateCovarianceMatrix> llt(A);

  // P lost positive definiteness through round-off: retry with a small,
  // growing diagonal jitter
  double jitter = 1e-9 * std::max(1.0, A.diagonal().cwiseAbs().maxCoeff());
  for (int attempt = 0; llt.info() != Eigen::Success && attempt < 6; ++attempt) {
    llt.compute(A + jitter * StateCovarianceMatrix::Identity());
    jitter *= 10.0;
  }

  if (llt.info() == Eigen::Success) {
    L = llt.matrixL();
  } else {
    // last resort: ignore the correlations
    L = A.diagonal().cwiseMax(0.0).cwiseSqrt().asDiagonal();
  }

  SigmaPoints X;
  X.col(0) = x_;
  for (int i = 0; i < state_size_; ++i) {
    X.col(1 + i) = x_ + L.col(i);
    X.col(1 + state_size_ + i) = x_ - L.col(i);
  }

  return X;
}

Filter::StateVector
UnscentedKalmanFilter::state_mean(const SigmaPoints &X) const {
  StateVector mean = X * Wm_;

  // angles: weighted circular mean, correct across the +-pi boundary
  for (int k = 3; k <= 5; ++k) {
    double sin_sum = 0.0;
    double cos_sum = 0.0;
    for (int i = 0; i < sigma_count_; ++i) {
      sin_sum += Wm_(i) * std::sin(X(k, i));
      cos_sum += Wm_(i) * std::cos(X(k, i));
    }
    mean(k) = std::atan2(sin_sum, cos_sum);
  }

  return mean;
}

Filter::StateVector
UnscentedKalmanFilter::state_residual(const StateVector &a,
                                      const StateVector &b) {
  StateVector d = a - b;
  for (int k = 3; k <= 5; ++k) {
    d(k) = wrap_angle(d(k));
  }
  return d;
}

Filter::MeasurementVector
UnscentedKalmanFilter::measurement_function(const StateVector &x) {
  return x.head<3>();
}

Filter::StateVector UnscentedKalmanFilter::get_state() const { return x_; }

Filter::StateCovarianceMatrix UnscentedKalmanFilter::get_covariance() const {
  return P_;
}

} // namespace msf_localization_core
