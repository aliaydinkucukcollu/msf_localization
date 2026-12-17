#include <cmath>
#include <iostream>

#include "filters/eskf.hpp"
#include "filters/motion_model.hpp"

namespace msf_localization_core {

namespace {

/// Skew-symmetric matrix: skew(a) * b = a x b
Eigen::Matrix3d skew(const Eigen::Vector3d &a) {
  Eigen::Matrix3d S;
  S << 0.0, -a.z(), a.y(),
       a.z(), 0.0, -a.x(),
       -a.y(), a.x(), 0.0;
  return S;
}

/// Exponential map: rotation vector -> unit quaternion
Eigen::Quaterniond exp_map(const Eigen::Vector3d &theta) {
  const double angle = theta.norm();
  if (angle < 1e-12) {
    // first order, exact up to normalization for tiny angles
    return Eigen::Quaterniond(1.0, 0.5 * theta.x(), 0.5 * theta.y(),
                              0.5 * theta.z()).normalized();
  }
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, theta / angle));
}

} // namespace

/**
 * @brief Constructor of Error-State Kalman Filter.
 *
 * The euler angle covariance of P0 is converted to the rotation vector
 * covariance of the error state: dtheta = E^-1(roll, pitch) * d_rpy.
 */
ErrorStateKalmanFilter::ErrorStateKalmanFilter(const StateVector &x0,
                                               const StateCovarianceMatrix &P0)
    : p_(x0.segment<3>(0)),
      q_(Eigen::Quaterniond(motion_model::rotation(x0(3), x0(4), x0(5))).normalized()),
      v_(x0.segment<3>(6)),
      P_(StateCovarianceMatrix::Zero()),
      F_(StateTransitionJacobian::Identity()),
      Q_(ProcessNoiseCovarianceMatrix::Zero()),
      H_(MeasurementJacobian::Zero()),
      R_(MeasurementCovarianceMatrix::Zero()) {

  StateCovarianceMatrix T_inv = StateCovarianceMatrix::Identity();
  T_inv.block<3, 3>(3, 3) = motion_model::euler_rate_inverse(x0(3), x0(4));
  P_ = T_inv * P0 * T_inv.transpose();

  // Process noise of [dp, dtheta, dv] per second, scaled by dt in predict()
  // (same values as the other filters).
  Q_.diagonal() << 0.1, 0.1, 0.1,    // position
                   0.05, 0.05, 0.05, // orientation
                   1.0, 1.0, 1.0;    // velocity

  // GNSS measures position only: dy = dp
  H_.block<3, 3>(0, 0).setIdentity();

  R_.diagonal() << 2.0, 2.0, 4.0;

  std::cout << "\n\nError-State Kalman Filter Initialized!\n\n";
}

/**
 * @brief Prediction step for Error-State Kalman Filter.
 *
 * Nominal state (R = R(q), a and w from the IMU):
 *
 *   p' = p + R * v * dt + 0.5 * R * a * dt^2
 *   q' = q * Exp(w * dt)
 *   v' = v + a * dt
 *
 * Error state (R_true = R * Exp(dtheta)):
 *
 *   dp'     = dp - R * [v]x * dtheta * dt - 0.5 * R * [a]x * dtheta * dt^2 + R * dv * dt
 *   dtheta' = Exp(w * dt)^T * dtheta
 *   dv'     = dv
 *
 *   P' = F * P * F^T + Q * dt
 */
void ErrorStateKalmanFilter::predict(const ControlVector &u, const double dt) {
  const Eigen::Vector3d a = u.head<3>();
  const Eigen::Vector3d w = u.tail<3>();

  const Eigen::Matrix3d R = q_.toRotationMatrix();
  const Eigen::Quaterniond dq = exp_map(w * dt);

  // ---- Error state Jacobian, evaluated at the previous nominal state ----
  F_.setIdentity();
  F_.block<3, 3>(0, 3) = -R * skew(v_) * dt - 0.5 * R * skew(a) * dt * dt;
  F_.block<3, 3>(0, 6) = R * dt;
  F_.block<3, 3>(3, 3) = dq.toRotationMatrix().transpose();

  // ---- Nominal state propagation ----
  p_ += R * v_ * dt + 0.5 * R * a * dt * dt;
  q_ = (q_ * dq).normalized();
  v_ += a * dt;

  // ---- Error covariance propagation ----
  P_ = F_ * P_ * F_.transpose() + Q_ * dt;
  P_ = 0.5 * (P_ + P_.transpose());
}

/**
 * @brief Correction step for Error-State Kalman Filter with the default
 * measurement covariance.
 */
void ErrorStateKalmanFilter::update(const MeasurementVector &y) {
  update(y, R_);
}

/**
 * @brief Correction step for Error-State Kalman Filter.
 *
 *  K  = P * H^T * (H * P * H^T + R)^-1
 *
 *  dx = K * (y - p)
 *
 *  P  = (I - K * H) * P * (I - K * H)^T + K * R * K^T   (Joseph form)
 *
 * followed by the injection of dx into the nominal state and the reset of
 * the error covariance.
 */
void ErrorStateKalmanFilter::update(const MeasurementVector &y,
                                    const MeasurementCovarianceMatrix &R) {
  const MeasurementCovarianceMatrix S = H_ * P_ * H_.transpose() + R;
  const KalmanGainMatrix K = P_ * H_.transpose() * S.inverse();

  const StateVector dx = K * (y - p_);

  const StateCovarianceMatrix I_KH = IdentityMatrix::Identity() - K * H_;
  P_ = I_KH * P_ * I_KH.transpose() + K * R * K.transpose();

  inject_and_reset(dx);
}

/**
 * @brief Injects the error state into the nominal state and resets it to zero.
 *
 *   p = p + dp,   q = q * Exp(dtheta),   v = v + dv
 *
 * The error covariance is moved to the new nominal orientation:
 *
 *   P = G * P * G^T,   G = diag(I, I - 0.5 * [dtheta]x, I)
 */
void ErrorStateKalmanFilter::inject_and_reset(const StateVector &dx) {
  const Eigen::Vector3d dtheta = dx.segment<3>(3);

  p_ += dx.segment<3>(0);
  q_ = (q_ * exp_map(dtheta)).normalized();
  v_ += dx.segment<3>(6);

  StateCovarianceMatrix G = StateCovarianceMatrix::Identity();
  G.block<3, 3>(3, 3) -= 0.5 * skew(dtheta);

  P_ = G * P_ * G.transpose();
  P_ = 0.5 * (P_ + P_.transpose());
}

Filter::StateCovarianceMatrix ErrorStateKalmanFilter::euler_jacobian() const {
  const Eigen::Vector3d rpy =
      motion_model::euler_from_rotation(q_.toRotationMatrix());

  StateCovarianceMatrix T = StateCovarianceMatrix::Identity();
  T.block<3, 3>(3, 3) = motion_model::euler_rate(rpy(0), rpy(1));
  return T;
}

Filter::StateVector ErrorStateKalmanFilter::get_state() const {
  StateVector x;
  x << p_, motion_model::euler_from_rotation(q_.toRotationMatrix()), v_;
  return x;
}

Filter::StateCovarianceMatrix ErrorStateKalmanFilter::get_covariance() const {
  const StateCovarianceMatrix T = euler_jacobian();
  return T * P_ * T.transpose();
}

Eigen::Quaterniond ErrorStateKalmanFilter::get_orientation() const { return q_; }

Filter::StateCovarianceMatrix ErrorStateKalmanFilter::get_error_covariance() const {
  return P_;
}

} // namespace msf_localization_core
