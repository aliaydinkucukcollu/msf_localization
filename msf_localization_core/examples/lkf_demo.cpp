#include <cmath>
#include <cstdio>
#include <iostream>
#include <random>

#include "filters/filter.hpp"
#include "filters/lkf.hpp"

using msf_localization_core::Filter;

constexpr double kPi{3.14159265358979323846};

/**
 * LKF demo: a vehicle drives on flat ground, accelerating along the map x axis
 * for the first 5 s and along the map y axis between 10 s and 15 s, while
 * turning with a constant yaw rate.
 *
 *  - IMU (prediction) at 100 Hz: acceleration (gravity removed) and angular
 *    velocity [ax, ay, az, wx, wy, wz]
 *  - GNSS (update) at 1 Hz: true position + Gaussian noise
 *
 * The LKF has no rotation model: acceleration is applied directly in the map
 * frame and orientation is integrated from the angular velocity. The ground
 * truth uses the same motion model, so the printed error comes from the GNSS
 * noise and the initial uncertainty only.
 */
int main() {
  constexpr double dt{0.01};          // IMU period [s] (100 Hz)
  constexpr int gnss_every{100};      // GNSS every 100 IMU samples (1 Hz)
  constexpr double duration{30.0};    // simulated time [s]
  constexpr int steps = static_cast<int>(duration / dt);

  // GNSS noise standard deviations [m] (match the LKF default R = diag(2, 2, 4))
  const double sigma_xy = std::sqrt(2.0);
  const double sigma_z = 2.0;

  std::mt19937 rng(42); // fixed seed for reproducible output
  std::normal_distribution<double> noise_xy(0.0, sigma_xy);
  std::normal_distribution<double> noise_z(0.0, sigma_z);

  // ---- Filter initialization ----
  // state: [x, y, z, roll, pitch, yaw, vx, vy, vz]^T
  Filter::StateVector x0 = Filter::StateVector::Zero();

  Filter::StateCovarianceMatrix P0 = Filter::StateCovarianceMatrix::Zero();
  P0.diagonal() << 1.0, 1.0, 1.0, 0.1, 0.1, 0.1, 0.5, 0.5, 0.5;

  msf_localization_core::LinearKalmanFilter lkf(x0, P0);

  // ---- Ground truth (planar motion, map-frame acceleration) ----
  double true_x{0.0}, true_y{0.0}, true_yaw{0.0}, true_vx{0.0}, true_vy{0.0};

  std::printf("%6s | %9s %9s | %9s %9s | %7s %7s | %7s\n", "t[s]", "true_x",
              "true_y", "lkf_x", "lkf_y", "yaw", "lkf_yaw", "err[m]");
  std::printf("-------+---------------------+---------------------+"
              "-----------------+--------\n");

  for (int k = 1; k <= steps; ++k) {
    const double t = k * dt;

    // IMU input: x acceleration for 5 s, y acceleration in 10-15 s,
    // constant yaw rate
    const double ax = (t <= 5.0) ? 0.5 : 0.0;              // m/s^2
    const double ay = (t > 10.0 && t <= 15.0) ? 0.3 : 0.0; // m/s^2
    const double wz = 0.1;                                 // rad/s

    Filter::ControlVector u;
    u << ax, ay, 0.0, 0.0, 0.0, wz;

    // propagate ground truth (same discretization as the LKF model)
    true_x += true_vx * dt + 0.5 * ax * dt * dt;
    true_y += true_vy * dt + 0.5 * ay * dt * dt;
    true_yaw += wz * dt;
    true_vx += ax * dt;
    true_vy += ay * dt;

    // prediction step with IMU
    lkf.predict(u, dt);

    // update step with GNSS
    if (k % gnss_every == 0) {
      Filter::MeasurementVector y;
      y << true_x + noise_xy(rng), true_y + noise_xy(rng), noise_z(rng);

      lkf.update(y);

      const Filter::StateVector x = lkf.get_state();
      const double err = std::hypot(x(0) - true_x, x(1) - true_y);

      std::printf("%6.1f | %9.3f %9.3f | %9.3f %9.3f | %7.3f %7.3f | %7.3f\n",
                  t, true_x, true_y, x(0), x(1),
                  std::remainder(true_yaw, 2.0 * kPi), x(5), err);
    }
  }

  std::cout << "\nFinal state vector [x, y, z, roll, pitch, yaw, vx, vy, vz]:\n"
            << lkf.get_state().transpose() << "\n";
  std::cout << "\nFinal state covariance matrix:\n" << lkf.get_covariance() << "\n";

  return 0;
}
