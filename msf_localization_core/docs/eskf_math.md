# Error-State Kalman Filter (ESKF)

Implementation: `include/filters/eskf.hpp`, `src/filters/eskf.cpp`.

The ESKF uses the same kinematics and inputs as the EKF / UKF (`ekf_math.md`). The difference is how the orientation and the uncertainty are represented.

## States

| | Symbol | Description |
|---|---|---|
| Nominal state | $p \in \mathbb{R}^3$ | position in `map` |
| | $q \in S^3$ | orientation `base_link` → `map` (unit quaternion), $R = R(q)$ |
| | $v \in \mathbb{R}^3$ | velocity in `base_link` |
| Error state | $\delta x = [\delta p,\ \delta\theta,\ \delta v] \in \mathbb{R}^9$ | $p_t = p + \delta p$, $R_t = R\,\mathrm{Exp}(\delta\theta)$, $v_t = v + \delta v$ |

The nominal state holds the estimate. The covariance $P$ belongs to the error state, which stays close to zero, so its linearization is accurate. $\delta\theta$ is a small rotation vector in the body frame, so it has no gimbal lock at pitch = ±90°, unlike the euler angle states of the EKF.

IMU input $u = [a,\ \omega]$: body frame acceleration (gravity removed) and angular velocity.

## Prediction

Nominal state, propagated without linearization:

$$
\begin{aligned}
p' &= p + R\,v\,\Delta t + \tfrac{1}{2} R\,a\,\Delta t^2 \\
q' &= q \otimes \mathrm{Exp}(\omega\,\Delta t) \\
v' &= v + a\,\Delta t
\end{aligned}
$$

Error state, from $R_t\,v_t \approx R\,v + R\,\delta v - R\,[v]_\times\,\delta\theta$:

$$
\begin{aligned}
\delta p' &= \delta p - R\,[v]_\times\,\delta\theta\,\Delta t - \tfrac{1}{2} R\,[a]_\times\,\delta\theta\,\Delta t^2 + R\,\delta v\,\Delta t \\
\delta\theta' &= \mathrm{Exp}(\omega\,\Delta t)^T\,\delta\theta \\
\delta v' &= \delta v
\end{aligned}
$$

$$
F = \begin{bmatrix}
I & -R[v]_\times\Delta t - \tfrac{1}{2}R[a]_\times\Delta t^2 & R\,\Delta t \\
0 & \mathrm{Exp}(\omega\Delta t)^T & 0 \\
0 & 0 & I
\end{bmatrix},
\qquad
P' = F\,P\,F^T + Q\,\Delta t
$$

$Q$ is the process noise per second of $[\delta p, \delta\theta, \delta v]$, using the same values as the other filters.

## GNSS update

The GNSS position measures the position error directly, $H = [I\ 0\ 0]$:

$$
\begin{aligned}
K &= P\,H^T\,(H\,P\,H^T + R_{gnss})^{-1} \\
\delta x &= K\,(y - p) \\
P &= (I - K H)\,P\,(I - K H)^T + K\,R_{gnss}\,K^T \quad \text{(Joseph form)}
\end{aligned}
$$

### Injection and reset

$$
p \leftarrow p + \delta p, \qquad q \leftarrow q \otimes \mathrm{Exp}(\delta\theta), \qquad v \leftarrow v + \delta v
$$

The error state is reset to zero. Its covariance is moved to the new nominal orientation:

$$
P \leftarrow G\,P\,G^T, \qquad G = \mathrm{diag}\left(I,\ I - \tfrac{1}{2}[\delta\theta]_\times,\ I\right)
$$

## Interface

All filters share the state `[x, y, z, roll, pitch, yaw, vx, vy, vz]`. The ESKF converts at the interface:

- `get_state()`: roll, pitch and yaw of $R(q)$ (ZYX convention).
- `get_covariance()`: $T\,P\,T^T$ with $T = \mathrm{diag}(I,\ E(\phi,\theta),\ I)$, because $\delta[\phi,\theta,\psi] = E\,\delta\theta$. $E$ is the euler rate matrix of the EKF. The ROS 2 node publishes this covariance. Only this reported value is singular at pitch = ±90°; the filter itself is not.
- constructor: the initial euler angle covariance $P_0$ is converted with $T^{-1} = \mathrm{diag}(I,\ E^{-1},\ I)$.
- `get_orientation()` and `get_error_covariance()` give the quaternion and the error state covariance directly.

## References

- J. Solà, *Quaternion kinematics for the error-state Kalman filter*, arXiv:1711.02508, 2017.
