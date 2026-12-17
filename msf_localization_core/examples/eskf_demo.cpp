#include <cmath>
#include <cstdio>
#include <iostream>
#include <random>

#include "filters/filter.hpp"
#include "filters/eskf.hpp"

using msf_localization_core::Filter;

constexpr double kPi{3.14159265358979323846};

/**
 * ESKF demo: a vehicle drives on flat ground, accelerating forward for the
 * first 5 s while turning with a constant yaw rate.
 *
 *  - IMU (prediction) at 100 Hz: body-frame acceleration (gravity removed)
 *    and angular velocity [ax, ay, az, wx, wy, wz]
 *  - GNSS (update) at 1 Hz: true position + Gaussian noise
 *
 * The scenario is the same as in ekf_demo and ukf_demo, so the outputs can be
 * compared directly. The ground truth uses the same motion model as the ESKF,
 * so the printed error comes from the GNSS noise and the initial uncertainty
 * only.
 */
int main() {
  constexpr double dt{0.01};          // IMU period [s] (100 Hz)
  constexpr int gnss_every{100};      // GNSS every 100 IMU samples (1 Hz)
  constexpr double duration{30.0};    // simulated time [s]
  constexpr int steps = static_cast<int>(duration / dt);

  // GNSS noise standard deviations [m] (match the ESKF default R = diag(2, 2, 4))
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

  // P0 is given for the euler angles and converted to the rotation vector
  // error state internally
  msf_localization_core::ErrorStateKalmanFilter eskf(x0, P0);

  // ---- Ground truth (planar motion: roll = pitch = 0) ----
  double true_x{0.0}, true_y{0.0}, true_yaw{0.0}, true_v{0.0};

  std::printf("%6s | %9s %9s | %9s %9s | %7s %8s | %7s\n", "t[s]", "true_x",
              "true_y", "eskf_x", "eskf_y", "yaw", "eskf_yaw", "err[m]");
  std::printf("-------+---------------------+---------------------+"
              "------------------+--------\n");

  for (int k = 1; k <= steps; ++k) {
    const double t = k * dt;

    // IMU input: forward acceleration for 5 s, constant yaw rate
    const double ax = (t <= 5.0) ? 0.5 : 0.0; // m/s^2
    const double wz = 0.1;                    // rad/s

    Filter::ControlVector u;
    u << ax, 0.0, 0.0, 0.0, 0.0, wz;

    // propagate ground truth (same discretization as the ESKF model)
    true_x += std::cos(true_yaw) * (true_v * dt + 0.5 * ax * dt * dt);
    true_y += std::sin(true_yaw) * (true_v * dt + 0.5 * ax * dt * dt);
    true_yaw += wz * dt;
    true_v += ax * dt;

    // prediction step with IMU
    eskf.predict(u, dt);

    // update step with GNSS
    if (k % gnss_every == 0) {
      Filter::MeasurementVector y;
      y << true_x + noise_xy(rng), true_y + noise_xy(rng), noise_z(rng);

      eskf.update(y);

      const Filter::StateVector x = eskf.get_state();
      const double err = std::hypot(x(0) - true_x, x(1) - true_y);

      std::printf("%6.1f | %9.3f %9.3f | %9.3f %9.3f | %7.3f %8.3f | %7.3f\n",
                  t, true_x, true_y, x(0), x(1),
                  std::remainder(true_yaw, 2.0 * kPi), x(5), err);
    }
  }

  std::cout << "\nFinal state vector [x, y, z, roll, pitch, yaw, vx, vy, vz]:\n"
            << eskf.get_state().transpose() << "\n";
  std::cout << "\nFinal state covariance matrix:\n" << eskf.get_covariance() << "\n";

  return 0;
}
