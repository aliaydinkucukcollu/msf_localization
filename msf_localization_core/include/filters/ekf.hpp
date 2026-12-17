#pragma once

#include "filter.hpp"

namespace msf_localization_core {

/**
 * @brief Extended Kalman Filter for State Estimation
 *
 * This class estimates current state via using IMU measurements and GNSS
 * measurements with nonlinear modeling.
 */
class ExtendedKalmanFilter final: public Filter {
public:
  /**
   * @brief Constructor of Extended Kalman Filter.
   *
   * @param x0 initial state
   * @param P0 initial covariance matrix
   */
  explicit ExtendedKalmanFilter(const StateVector& x0, const StateCovarianceMatrix& P0);


  /**
   * @brief Destructor.
   */
  ~ExtendedKalmanFilter() = default;

  /**
   * @brief Performs prediction step for Extended Kalman Filter.
   *
   * @param u control input
   * @param dt time elapsed since the previous prediction [s]
   */
  void predict(const ControlVector &u, double dt) override;

  /**
   * @brief Performs update step with the default measurement covariance.
   *
   * @param y measurement input
   */
  void update(const MeasurementVector &y) override;

  /**
   * @brief Performs update step with a given measurement covariance.
   *
   * @param y measurement input
   * @param R measurement covariance matrix
   */
  void update(const MeasurementVector &y,
              const MeasurementCovarianceMatrix &R) override;

  /**
   * @brief Returns current state vector.
   */
  Filter::StateVector get_state() const override;

  /**
   * @brief Returns current state covariance matrix.
   */
  Filter::StateCovarianceMatrix get_covariance() const override;

private:

  /// Current estimated state 9-DoF [x, y, z, roll, pitch, yaw, vx, vy, vz]^T
  StateVector x_;

  /// State covariance matrix
  StateCovarianceMatrix P_;

  /// ∂f/∂x
  StateTransitionJacobian F_;

  /// Process noise covariance per second (scaled by dt in predict)
  ProcessNoiseCovarianceMatrix Q_;

  /// Kalman Gain
  KalmanGainMatrix K_;

  /// Measurement Function
  MeasurementFunction g_;

  /// Measurement Jacobian
  MeasurementJacobian G_;

  /// Default measurement covariance matrix
  MeasurementCovarianceMatrix R_;

};

} // namespace msf_localization_core