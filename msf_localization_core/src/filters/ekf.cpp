#include <cmath>
#include <iostream>

#include "filters/ekf.hpp"
#include "filters/filter.hpp"
#include "filters/motion_model.hpp"

namespace msf_localization_core {

using motion_model::wrap_angle;

/**
 * @brief Constructor of Extended Kalman Filter.
 *
 * @param x0 initial state
 * @param P0 initial covariance matrix
 */
ExtendedKalmanFilter::ExtendedKalmanFilter(const StateVector &x0,
                                           const StateCovarianceMatrix &P0)
    : x_(x0), P_(P0),
      F_(StateTransitionJacobian::Identity()),
      Q_(ProcessNoiseCovarianceMatrix::Zero()),
      K_(KalmanGainMatrix::Zero()),
      g_(MeasurementFunction::Zero()),
      G_(MeasurementJacobian::Zero()),
      R_(MeasurementCovarianceMatrix::Zero()) {

  // Process noise per second, scaled by dt in predict()
  // (equal to the previous per-step values at dt = 0.1 s).
  Q_.diagonal() << 0.1, 0.1, 0.1,    // position
                   0.05, 0.05, 0.05, // orientation
                   1.0, 1.0, 1.0;    // velocity

  // GNSS measures position only: g(x) = [x, y, z]^T
  G_ << 1, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 1, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 1, 0, 0, 0, 0, 0, 0;

  R_.diagonal() << 2.0, 2.0, 4.0;

  std::cout << "\n\nExtended Kalman Filter Initialized!\n\n";
}

/**
 * @brief Prediction step for Extended Kalman Filter.
 *
 *   x_ = f(x_, u)
 *
 *   P_ = F_ * P_ * F_^T + Q * dt
 *
 * Motion model (see docs/ekf_math.ipynb), R = Rz(yaw) * Ry(pitch) * Rx(roll):
 *
 *   p'   = p + R * v * dt + 0.5 * R * a * dt^2
 *   rpy' = rpy + E(roll, pitch) * w * dt
 *   v'   = v + a * dt
 */
void ExtendedKalmanFilter::predict(const ControlVector &u, const double dt) {
  // get current state variables (linearization point)
  const double roll = x_(3);  // rad
  const double pitch = x_(4); // rad
  const double yaw = x_(5);   // rad
  const double vx = x_(6);
  const double vy = x_(7);
  const double vz = x_(8);

  // get control variables
  // linear acceleration in m/s^2
  const double ax = u(0);
  const double ay = u(1);
  const double az = u(2);
  // angular velocity should be in rad/sec (wx does not appear in F)
  const double wy = u(4);
  const double wz = u(5);

  const double sr = std::sin(roll);
  const double cr = std::cos(roll);

  const double sp = std::sin(pitch);
  const double cp = std::cos(pitch);
  const double tp = std::tan(pitch);

  const double sy = std::sin(yaw);
  const double cy = std::cos(yaw);

  // ---- Jacobian F = df/dx, evaluated at the previous state ----
  F_(0, 3) = (vy * (sr * sy + sp * cr * cy) + vz * (-sr * sp * cy + sy * cr)) * dt +
             (ay * (sr * sy + sp * cr * cy) + az * (- sr * sp * cy + sy * cr)) * dt * dt * 0.5;
  F_(0, 4) = (-vx * sp * cy + vy * sr * cy * cp + vz * cr * cy * cp) * dt +
             (-ax * sp * cy + ay * sr * cy * cp + az * cr * cy * cp) * dt * dt * 0.5;
  F_(0, 5) = (-vx * sy * cp + vy * (-sr*sy*sp-cr*cy) + vz*(sr * cy - sy * sp * cr)) * dt +
             (-ax * sy * cp + ay * (-sr * sy * sp - cr * cy) + az * (sr * cy - sy * sp * cr)) * dt * dt * 0.5;
  F_(0, 6) = cy * cp * dt;
  F_(0, 7) = (sr * sp * cy - sy * cr) * dt;
  F_(0, 8) = (sr * sy + sp * cr * cy) * dt;


  F_(1, 3) = (vy * (-sr * cy + sy * sp * cr) + vz * (-sr * sy * sp - cr * cy)) * dt +
             (ay * (- sr * cy + sy * sp * cr) + az * (- sr * sy * sp - cr * cy)) * dt * dt * 0.5;
  F_(1, 4) = (-vx * sy * sp + vy * sr * sy * cp + vz * sy * cr * cp) * dt +
             (-ax * sy * sp + ay * sr * sy * cp + az * sy * cr * cp) * dt * dt * 0.5;
  F_(1, 5) = (vx * cy * cp + vy * (sr * sp * cy - sy * cr) + vz * (sr * sy + sp * cr * cy)) * dt +
             (ax * cy * cp + ay * (sr * sp * cy - sy * cr) + az * (sr * sy + sp * cr * cy)) * dt * dt * 0.5;
  F_(1, 6) = sy * cp * dt;
  F_(1, 7) = (sr * sy * sp + cr * cy) * dt;
  F_(1, 8) = (-sr * cy + sy * sp * cr) * dt;


  F_(2, 3) = (vy * cr * cp - vz * sr * cp) * dt +
             (ay * cr * cp - az * sr * cp) * dt * dt * 0.5;
  F_(2, 4) = (-vx * cp - vy * sr * sp - vz * sp * cr) * dt +
             (-ax * cp - ay * sr * sp - az * sp * cr) * dt * dt * 0.5;
  F_(2, 6) = -sp * dt;
  F_(2, 7) = sr * cp * dt;
  F_(2, 8) = cr * cp * dt;

  F_(3, 3) = (wy * cr * tp - wz * sr * tp) * dt + 1;
  F_(3, 4) = (wy * (std::pow(tp, 2) + 1) * sr + wz * (std::pow(tp, 2) + 1) * cr) * dt;


  F_(4, 3) = (-wy * sr - wz * cr) * dt;

  F_(5, 3) = (wy * (cr / cp) - wz * (sr / cp)) * dt;
  F_(5, 4) = ((wy * sr * sp + wz * sp * cr) / std::pow(cp, 2)) * dt;

  // ---- Nonlinear state propagation x = f(x, u) ----
  x_ = motion_model::propagate(x_, u, dt);

  // Update the state covariance matrix
  P_ = F_ * P_ * F_.transpose() + Q_ * dt;
}

/**
 * @brief Correction step for Extended Kalman Filter with the default
 * measurement covariance.
 */
void ExtendedKalmanFilter::update(const MeasurementVector &y) {
  update(y, R_);
}

/**
 * @brief Correction step for Extended Kalman Filter.
 *
 *  K_ = P_ * G_^T * (G_ * P_ * G_^T + R)^-1
 *
 *  x_ = x_ + K_ * (y_ - g(x_))
 *
 *  P_ = (I - K_ * G_) * P_ * (I - K_ * G_)^T + K_ * R * K_^T   (Joseph form)
 */
void ExtendedKalmanFilter::update(const MeasurementVector &y,
                                  const MeasurementCovarianceMatrix &R) {
  // Compute the Kalman Gain
  K_ = P_ * G_.transpose() * (G_ * P_ * G_.transpose() + R).inverse();

  // Update the state estimate
  x_ = x_ + K_ * (y - G_ * x_);

  x_(3) = wrap_angle(x_(3));
  x_(5) = wrap_angle(x_(5));

  const IdentityMatrix I = IdentityMatrix::Identity();
  const StateCovarianceMatrix I_KG = I - K_ * G_;

  // Update the state covariance matrix (Joseph form keeps P symmetric and PSD)
  P_ = I_KG * P_ * I_KG.transpose() + K_ * R * K_.transpose();
}

Filter::StateVector ExtendedKalmanFilter::get_state() const { return x_; }

Filter::StateCovarianceMatrix ExtendedKalmanFilter::get_covariance() const {
  return P_;
}

} // namespace msf_localization_core
