#include <iostream>

#include "filters/filter.hpp"
#include "filters/lkf.hpp"

namespace msf_localization_core {

  /**
   * @brief Constructor of Linear Kalman Filter.
   *
   * @param x0 initial state
   * @param P0 initial covariance matrix
   */
LinearKalmanFilter::LinearKalmanFilter(const StateVector& x0, const StateCovarianceMatrix& P0)
    : x_(x0), P_(P0),
      A_(StateTransitionMatrix::Identity()), B_(ControlMatrix::Zero()),
      Q_(ProcessNoiseCovarianceMatrix::Zero()), K_(KalmanGainMatrix::Zero()),
      C_(MeasurementMatrix::Zero()), R_(MeasurementCovarianceMatrix::Zero()) {

  // Process noise per second, scaled by dt in predict()
  // (equal to the previous per-step values at dt = 0.1 s).
  Q_.diagonal() << 0.1, 0.1, 0.1,    // position
                   0.05, 0.05, 0.05, // orientation
                   1.0, 1.0, 1.0;    // velocity

  C_ << 1, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 1, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 1, 0, 0, 0, 0, 0, 0;

  R_.diagonal() << 2.0, 2.0, 4.0;

  std::cout << "\n\nLinear Kalman Filter Initialized!\n\n";
}

/**
 * @brief Prediction step for Linear Kalman Filter.
 *
 *   x_ = A_ * x_ +  B * u
 *
 *   P_ = A_ * P_ * A_^T + Q * dt
 */
void LinearKalmanFilter::predict(const ControlVector &u, const double dt) {
  const double half_dt2 = 0.5 * dt * dt;

  // A = [ I  0  I*dt ]      B = [ I*dt^2/2  0    ]
  //     [ 0  I  0    ]          [ 0         I*dt ]
  //     [ 0  0  I    ]          [ I*dt      0    ]
  A_.setIdentity();
  A_.block<3, 3>(0, 6) = Eigen::Matrix3d::Identity() * dt;

  B_.setZero();
  B_.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * half_dt2;
  B_.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * dt;
  B_.block<3, 3>(6, 0) = Eigen::Matrix3d::Identity() * dt;

  x_ = A_ * x_ + B_ * u;

  P_ = (A_ * P_ * A_.transpose()) + Q_ * dt;
}

/**
 * @brief Update step for Linear Kalman Filter with the default covariance.
 */
void LinearKalmanFilter::update(const MeasurementVector &y) {
  update(y, R_);
}

/**
 * @brief Update step for Linear Kalman Filter.
 *
 *  K_ = P_ * C_^T * (C_ * P_ * C_^T + R)^-1
 *
 *  x_ = x_ + K_ * (y_ - C_ * x_)
 *
 *  P_ = (I - K_ * C_) * P_ * (I - K_ * C_)^T + K_ * R * K_^T   (Joseph form)
 */
void LinearKalmanFilter::update(const MeasurementVector &y,
                                const MeasurementCovarianceMatrix &R) {
  K_ = P_ * C_.transpose() * ((C_ * P_ * C_.transpose()) + R).inverse();

  x_ = x_ + (K_ * (y - C_ * x_));

  const IdentityMatrix I = IdentityMatrix::Identity();
  const StateCovarianceMatrix I_KC = I - (K_ * C_);

  // Joseph form keeps P symmetric and positive semi-definite
  P_ = I_KC * P_ * I_KC.transpose() + K_ * R * K_.transpose();
}

Filter::StateVector LinearKalmanFilter::get_state() const {
  return x_;
}

Filter::StateCovarianceMatrix LinearKalmanFilter::get_covariance() const {
  return P_;
}

} // namespace msf_localization_core
