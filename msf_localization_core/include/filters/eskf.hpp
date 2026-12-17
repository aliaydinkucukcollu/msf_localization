#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "filter.hpp"

namespace msf_localization_core {

/**
 * @brief Error-State Kalman Filter for State Estimation
 *
 * The filter keeps two states (see docs/eskf_math.md):
 *
 *  - nominal state: position p (map), orientation q (unit quaternion,
 *    body -> map) and body velocity v. It is propagated with the nonlinear
 *    kinematics without any linearization:
 *
 *      p' = p + R(q) * v * dt + 0.5 * R(q) * a * dt^2
 *      q' = q * Exp(w * dt)
 *      v' = v + a * dt
 *
 *  - error state dx = [dp, dtheta, dv] with the orientation error as a small
 *    rotation vector in the body frame, R_true = R(q) * Exp(dtheta). Only the
 *    error state has a covariance. It is always close to zero, so its
 *    linearization is accurate and has no euler angle singularity.
 *
 * A GNSS update estimates dx, injects it into the nominal state and resets the
 * error covariance.
 *
 * The public interface uses the same 9-DoF state as the other filters,
 * [x, y, z, roll, pitch, yaw, vx, vy, vz]: get_state() converts q to euler
 * angles, and the constructor / get_covariance() convert between the euler
 * angle covariance and the rotation vector covariance (d_rpy = E * dtheta).
 */
class ErrorStateKalmanFilter final : public Filter {
public:
  /**
   * @brief Constructor of Error-State Kalman Filter.
   *
   * @param x0 initial state [x, y, z, roll, pitch, yaw, vx, vy, vz]^T
   * @param P0 initial covariance matrix of x0 (euler angle orientation)
   */
  explicit ErrorStateKalmanFilter(const StateVector &x0,
                                  const StateCovarianceMatrix &P0);

  /**
   * @brief Destructor.
   */
  ~ErrorStateKalmanFilter() = default;

  /**
   * @brief Propagates the nominal state and the error covariance.
   *
   * @param u IMU input [ax, ay, az, wx, wy, wz]^T (body frame, gravity removed)
   * @param dt time elapsed since the previous prediction [s]
   */
  void predict(const ControlVector &u, double dt) override;

  /**
   * @brief Performs update step with the default measurement covariance.
   *
   * @param y GNSS position measurement
   */
  void update(const MeasurementVector &y) override;

  /**
   * @brief Performs update step with a given measurement covariance.
   *
   * @param y GNSS position measurement
   * @param R measurement covariance matrix
   */
  void update(const MeasurementVector &y,
              const MeasurementCovarianceMatrix &R) override;

  /**
   * @brief Returns current state [x, y, z, roll, pitch, yaw, vx, vy, vz]^T.
   */
  Filter::StateVector get_state() const override;

  /**
   * @brief Returns current covariance of [x, y, z, roll, pitch, yaw, vx, vy, vz]
   * (the error covariance mapped to euler angles, singular at pitch = +-90°).
   */
  Filter::StateCovarianceMatrix get_covariance() const override;

  /**
   * @brief Returns current orientation (body -> map).
   */
  Eigen::Quaterniond get_orientation() const;

  /**
   * @brief Returns current error state covariance of [dp, dtheta, dv].
   */
  Filter::StateCovarianceMatrix get_error_covariance() const;

private:
  /**
   * @brief Adds the estimated error state to the nominal state and resets the
   * error covariance.
   */
  void inject_and_reset(const StateVector &dx);

  /**
   * @brief Jacobian of [x, y, z, roll, pitch, yaw, vx, vy, vz] with respect to
   * the error state [dp, dtheta, dv] at the current orientation.
   */
  StateCovarianceMatrix euler_jacobian() const;

  /// Nominal position in map frame [m]
  Eigen::Vector3d p_;

  /// Nominal orientation body -> map
  Eigen::Quaterniond q_;

  /// Nominal velocity in body frame [m/s]
  Eigen::Vector3d v_;

  /// Error state covariance of [dp, dtheta, dv]
  StateCovarianceMatrix P_;

  /// Error state transition Jacobian
  StateTransitionJacobian F_;

  /// Process noise covariance per second (scaled by dt in predict)
  ProcessNoiseCovarianceMatrix Q_;

  /// Measurement Jacobian with respect to the error state
  MeasurementJacobian H_;

  /// Default measurement covariance matrix
  MeasurementCovarianceMatrix R_;
};

} // namespace msf_localization_core
