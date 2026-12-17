#pragma once

#include "filter.hpp"

namespace msf_localization_core {

/**
 * @brief Kalman Filter (Linear) for state estimation.
 *
 * This class estimates current state using IMU measurements for prediction and
 * GNSS measurements for update via assuming the model as linear.
 */
class LinearKalmanFilter final: public Filter {
public:
  /**
   * @brief Constructor of Linear Kalman Filter.
   *
   * @param x0 initial state
   * @param P0 initial covariance matrix
   */
  explicit LinearKalmanFilter(const StateVector& x0, const StateCovarianceMatrix& P0);

  /**
   * @brief Destructor.
   */
  ~LinearKalmanFilter() = default;

  /**
   * @brief Performs prediction step for Kalman Filters.
   *
   * @param u IMU measurement 6-DoF [ax, ay, az, wx, wy, wz]^T
   * @param dt time elapsed since the previous prediction [s]
   */
  void predict(const ControlVector &u, double dt) override;

  /**
   * @brief Performs update step with the default measurement covariance.
   *
   * @param y GNSS position measurement 3-DoF [px, py, pz]^T
   */
  void update(const MeasurementVector &y) override;

  /**
   * @brief Performs update step with a given measurement covariance.
   *
   * @param y GNSS position measurement 3-DoF [px, py, pz]^T
   * @param R measurement covariance matrix
   */
  void update(const MeasurementVector &y,
              const MeasurementCovarianceMatrix &R) override;

  /**
   * @brief Returns current state vector.
   */
  StateVector get_state() const override;

  /**
   * @brief Returns current state covariance matrix.
   */
  StateCovarianceMatrix get_covariance() const override;

private:
  /// Current estimated state 9-DoF [x, y, z, roll, pitch, yaw, vx, vy, vz]^T
  StateVector x_;

  /// State covariance matrix
  StateCovarianceMatrix P_;

  /// State transition matrix
  StateTransitionMatrix A_;

  /// Control matrix
  ControlMatrix B_;

  /// Process noise covariance per second (scaled by dt in predict)
  ProcessNoiseCovarianceMatrix Q_;

  /// Kalman Gain
  KalmanGainMatrix K_;

  /// Measurement matrix
  MeasurementMatrix C_;

  /// Default measurement covariance matrix
  MeasurementCovarianceMatrix R_;
};
} // namespace msf_localization_core