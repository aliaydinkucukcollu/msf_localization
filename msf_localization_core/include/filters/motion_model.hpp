#pragma once

#include <algorithm>
#include <cmath>

#include <Eigen/Dense>

#include "filter.hpp"

namespace msf_localization_core {
namespace motion_model {

/**
 * @brief Wraps an angle to [-pi, pi].
 */
inline double wrap_angle(const double angle) {
  constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
  return std::remainder(angle, kTwoPi);
}

/**
 * @brief Rotation matrix body -> world, ZYX convention:
 * R = Rz(yaw) * Ry(pitch) * Rx(roll).
 */
inline Eigen::Matrix3d rotation(const double roll, const double pitch,
                                const double yaw) {
  const double sr = std::sin(roll), cr = std::cos(roll);
  const double sp = std::sin(pitch), cp = std::cos(pitch);
  const double sy = std::sin(yaw), cy = std::cos(yaw);

  Eigen::Matrix3d R;
  R << cy * cp, sr * sp * cy - sy * cr, sr * sy + sp * cr * cy,
       sy * cp, sr * sp * sy + cr * cy, -sr * cy + sy * sp * cr,
       -sp,     sr * cp,                cr * cp;
  return R;
}

/**
 * @brief Maps body angular velocity to euler angle rates:
 * d(roll, pitch, yaw)/dt = E(roll, pitch) * w.
 */
inline Eigen::Matrix3d euler_rate(const double roll, const double pitch) {
  const double sr = std::sin(roll), cr = std::cos(roll);
  const double cp = std::cos(pitch), tp = std::tan(pitch);

  Eigen::Matrix3d E;
  E << 1.0, sr * tp, cr * tp,
       0.0, cr,      -sr,
       0.0, sr / cp, cr / cp;
  return E;
}

/**
 * @brief Inverse of euler_rate(): maps euler angle rates to body angular
 * velocity, w = E^-1(roll, pitch) * d(roll, pitch, yaw)/dt. Unlike E it is
 * defined for every pitch.
 */
inline Eigen::Matrix3d euler_rate_inverse(const double roll, const double pitch) {
  const double sr = std::sin(roll), cr = std::cos(roll);
  const double sp = std::sin(pitch), cp = std::cos(pitch);

  Eigen::Matrix3d E_inv;
  E_inv << 1.0, 0.0, -sp,
           0.0, cr,  sr * cp,
           0.0, -sr, cr * cp;
  return E_inv;
}

/**
 * @brief Euler angles (roll, pitch, yaw) of a rotation matrix in the ZYX
 * convention of rotation(). Pitch is in [-pi/2, pi/2], roll and yaw in
 * [-pi, pi].
 */
inline Eigen::Vector3d euler_from_rotation(const Eigen::Matrix3d &R) {
  const double sp = std::max(-1.0, std::min(1.0, -R(2, 0)));
  return {std::atan2(R(2, 1), R(2, 2)), std::asin(sp), std::atan2(R(1, 0), R(0, 0))};
}

/**
 * @brief Nonlinear motion model x_k+1 = f(x_k, u_k) used by the EKF and UKF
 * (see docs/ekf_math.ipynb). The ESKF uses the same kinematics with the
 * orientation integrated as a quaternion.
 *
 *   p'   = p + R * v * dt + 0.5 * R * a * dt^2
 *   rpy' = rpy + E(roll, pitch) * w * dt
 *   v'   = v + a * dt
 *
 * @param x state [x, y, z, roll, pitch, yaw, vx, vy, vz]^T
 * @param u IMU input [ax, ay, az, wx, wy, wz]^T (body frame, gravity removed)
 * @param dt time step [s]
 * @return propagated state with roll and yaw wrapped to [-pi, pi]
 */
inline Filter::StateVector propagate(const Filter::StateVector &x,
                                     const Filter::ControlVector &u,
                                     const double dt) {
  const Eigen::Matrix3d R = rotation(x(3), x(4), x(5));
  const Eigen::Matrix3d E = euler_rate(x(3), x(4));

  const Eigen::Vector3d v = x.segment<3>(6);
  const Eigen::Vector3d a = u.head<3>();
  const Eigen::Vector3d w = u.tail<3>();

  Filter::StateVector next = x;
  next.segment<3>(0) += R * v * dt + 0.5 * R * a * dt * dt;
  next.segment<3>(3) += E * w * dt;
  next.segment<3>(6) += a * dt;

  next(3) = wrap_angle(next(3));
  next(5) = wrap_angle(next(5));

  return next;
}

} // namespace motion_model
} // namespace msf_localization_core
