#pragma once

#include "filter.hpp"

namespace msf_localization_core {

/**
 * @brief Unscented Kalman Filter for State Estimation.
 *
 * This class estimates current state using IMU measurements for prediction and
 * GNSS measurements for update. It uses the same nonlinear motion model as the
 * Extended Kalman Filter, but propagates a set of sigma points through the
 * model instead of linearizing it with a Jacobian (scaled unscented transform,
 * Van der Merwe weights).
 */
class UnscentedKalmanFilter final : public Filter {
public:
  /**
   * @brief Constructor of Unscented Kalman Filter.
   *
   * @param x0 initial state
   * @param P0 initial covariance matrix
   * @param alpha spread of the sigma points around the mean (0 < alpha <= 1)
   * @param beta prior knowledge of the distribution (2 is optimal for Gaussian)
   * @param kappa secondary scaling parameter
   */
  explicit UnscentedKalmanFilter(const StateVector &x0,
                                 const StateCovarianceMatrix &P0,
                                 double alpha = 1.0, double beta = 2.0,
                                 double kappa = 0.0);

  /**
   * @brief Destructor.
   */
  ~UnscentedKalmanFilter() = default;

  /**
   * @brief Performs prediction step for Unscented Kalman Filter.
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
  /// Number of sigma points (2n + 1)
  static constexpr int sigma_count_ = 2 * state_size_ + 1;

  using SigmaPoints = Eigen::Matrix<double, state_size_, sigma_count_>;
  using MeasurementSigmaPoints =
      Eigen::Matrix<double, measurement_size_, sigma_count_>;
  using Weights = Eigen::Matrix<double, sigma_count_, 1>;

  /**
   * @brief Generates 2n + 1 sigma points from the current mean and covariance.
   */
  SigmaPoints generate_sigma_points() const;

  /**
   * @brief Weighted mean of state sigma points (circular mean for angles).
   */
  StateVector state_mean(const SigmaPoints &X) const;

  /**
   * @brief State difference a - b with angle differences wrapped to [-pi, pi].
   */
  static StateVector state_residual(const StateVector &a, const StateVector &b);

  /**
   * @brief Measurement model: GNSS measures position, h(x) = [x, y, z]^T.
   */
  static MeasurementVector measurement_function(const StateVector &x);

  /// Current estimated state 9-DoF [x, y, z, roll, pitch, yaw, vx, vy, vz]^T
  StateVector x_;

  /// State covariance matrix
  StateCovarianceMatrix P_;

  /// Sigma point scaling: lambda = alpha^2 * (n + kappa) - n
  double lambda_;

  /// Weights for the mean
  Weights Wm_;

  /// Weights for the covariance
  Weights Wc_;

  /// Process noise covariance per second (scaled by dt in predict)
  ProcessNoiseCovarianceMatrix Q_;

  /// Kalman Gain
  KalmanGainMatrix K_;

  /// Default measurement covariance matrix
  MeasurementCovarianceMatrix R_;
};

} // namespace msf_localization_core
