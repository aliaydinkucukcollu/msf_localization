# Linear Kalman Filter (LKF)

Implementation: `include/filters/lkf.hpp`, `src/filters/lkf.cpp`.

The LKF is the simplest filter of the library. It uses a linear constant acceleration model, where the IMU input drives the states directly without using the orientation. It is the baseline for the nonlinear filters (EKF, UKF, ESKF), which share its state, inputs and noise values.

## State and Inputs

| | Symbol | Description |
|---|---|---|
| State | $x = [p,\ \Theta,\ v] \in \mathbb{R}^9$ | $p = [x, y, z]$ position, $\Theta = [\phi, \theta, \psi]$ roll, pitch, yaw, $v = [v_x, v_y, v_z]$ velocity |
| IMU input | $u = [a,\ \omega] \in \mathbb{R}^6$ | linear acceleration (gravity removed) and angular velocity |
| GNSS measurement | $y \in \mathbb{R}^3$ | ENU position in `map` |

The model treats $a$ and $v$ as if they were given in the `map` frame, and $\omega$ as the euler angle rates. The LKF does not rotate the IMU input by the estimated orientation. This is exact only when the IMU axes are aligned with the `map` frame (level and yaw = 0). For a turning vehicle the position comes mainly from the GNSS updates. The EKF / UKF / ESKF model the rotation.

## Prediction

Constant acceleration kinematics over the time step $\Delta t$:

$$
\begin{aligned}
p' &= p + v\,\Delta t + \tfrac{1}{2}\,a\,\Delta t^2 \\
\Theta' &= \Theta + \omega\,\Delta t \\
v' &= v + a\,\Delta t
\end{aligned}
$$

In matrix form $x' = A\,x + B\,u$, with $A$ and $B$ rebuilt for every $\Delta t$:

$$
A = \begin{bmatrix}
I & 0 & I\,\Delta t \\
0 & I & 0 \\
0 & 0 & I
\end{bmatrix},
\qquad
B = \begin{bmatrix}
\tfrac{1}{2} I\,\Delta t^2 & 0 \\
0 & I\,\Delta t \\
I\,\Delta t & 0
\end{bmatrix}
$$

$$
P' = A\,P\,A^T + Q\,\Delta t
$$

$Q$ is the process noise per second, so the added uncertainty does not depend on the IMU rate:

$$
Q = \mathrm{diag}(\underbrace{0.1,\ 0.1,\ 0.1}_{p\ [m^2/s]},\ \underbrace{0.05,\ 0.05,\ 0.05}_{\Theta\ [rad^2/s]},\ \underbrace{1,\ 1,\ 1}_{v\ [m^2/s^3]})
$$

## GNSS Update

The GNSS position measures the first three states, $y = C\,x + \nu$:

$$
C = \begin{bmatrix} I & 0 & 0 \end{bmatrix},
\qquad
\nu \sim \mathcal{N}(0,\ R_{gnss})
$$

$$
\begin{aligned}
K &= P\,C^T\,(C\,P\,C^T + R_{gnss})^{-1} \\
x &= x + K\,(y - C\,x) \\
P &= (I - K C)\,P\,(I - K C)^T + K\,R_{gnss}\,K^T \quad \text{(Joseph form)}
\end{aligned}
$$

The Joseph form keeps $P$ symmetric and positive semi-definite against round-off errors.

$R_{gnss}$ is the covariance reported by the receiver (`NavSatFix.position_covariance`) when it is known, otherwise the default:

$$
R_{gnss} = \mathrm{diag}(2,\ 2,\ 4)\ [m^2]
$$

## Interface

- `predict(u, dt)`: prediction with the IMU input and the time since the previous prediction.
- `update(y)` / `update(y, R)`: GNSS update with the default or the given covariance.
- `get_state()`, `get_covariance()`: $x$ and $P$.

The angles are not wrapped to $[-\pi, \pi]$.

## References

- R. E. Kalman, *A New Approach to Linear Filtering and Prediction Problems*, Journal of Basic Engineering, 1960.
- D. Simon, *Optimal State Estimation: Kalman, H∞, and Nonlinear Approaches*, Wiley, 2006.
