# Extended Kalman Filter (EKF)

Implementation: `include/filters/ekf.hpp`, `src/filters/ekf.cpp`, motion model in `include/filters/motion_model.hpp`.
Symbolic derivation (SymPy): `ekf_math.ipynb`.

The EKF uses a nonlinear motion model: the IMU input is given in the body frame (`base_link`) and is rotated into the `map` frame by the estimated orientation. The model is linearized around the current estimate at every step. The UKF and the ESKF use the same motion model.

## State and Inputs

| | Symbol | Description |
|---|---|---|
| State | $x = [p,\ \Theta,\ v] \in \mathbb{R}^9$ | $p = [x, y, z]$ position in `map`, $\Theta = [\phi, \theta, \psi]$ roll, pitch, yaw, $v = [v_x, v_y, v_z]$ velocity in `base_link` |
| IMU input | $u = [a,\ \omega] \in \mathbb{R}^6$ | body frame linear acceleration (gravity removed) and angular velocity |
| GNSS measurement | $y \in \mathbb{R}^3$ | ENU position in `map` |

Orientation `base_link` → `map` in the ZYX convention:

$$
R(\Theta) = R_z(\psi)\,R_y(\theta)\,R_x(\phi) =
\begin{bmatrix}
c_\psi c_\theta & s_\phi s_\theta c_\psi - s_\psi c_\phi & s_\phi s_\psi + s_\theta c_\phi c_\psi \\
s_\psi c_\theta & s_\phi s_\theta s_\psi + c_\phi c_\psi & -s_\phi c_\psi + s_\psi s_\theta c_\phi \\
-s_\theta & s_\phi c_\theta & c_\phi c_\theta
\end{bmatrix}
$$

The body angular velocity maps to the euler angle rates, $\dot\Theta = E(\phi, \theta)\,\omega$:

$$
E(\phi, \theta) =
\begin{bmatrix}
1 & s_\phi t_\theta & c_\phi t_\theta \\
0 & c_\phi & -s_\phi \\
0 & s_\phi / c_\theta & c_\phi / c_\theta
\end{bmatrix}
$$

$s$, $c$ and $t$ stand for $\sin$, $\cos$ and $\tan$.

## Prediction

Nonlinear motion model $x' = f(x, u)$ (`motion_model::propagate`):

$$
\begin{aligned}
p' &= p + R(\Theta)\,v\,\Delta t + \tfrac{1}{2}\,R(\Theta)\,a\,\Delta t^2 \\
\Theta' &= \Theta + E(\phi, \theta)\,\omega\,\Delta t \\
v' &= v + a\,\Delta t
\end{aligned}
$$

Roll and yaw are wrapped to $[-\pi, \pi]$ after each step.

The covariance is propagated with the Jacobian $F = \partial f / \partial x$, evaluated at the previous estimate:

$$
P' = F\,P\,F^T + Q\,\Delta t
$$

### Jacobian

With the body frame displacement $s = v\,\Delta t + \tfrac{1}{2}\,a\,\Delta t^2$:

$$
F = \begin{bmatrix}
I & F_{p\Theta} & R(\Theta)\,\Delta t \\
0 & I + F_{\Theta\Theta}\,\Delta t & 0 \\
0 & 0 & I
\end{bmatrix}
$$

$$
F_{p\Theta} = \begin{bmatrix}
\dfrac{\partial R}{\partial \phi}\,s & \dfrac{\partial R}{\partial \theta}\,s & \dfrac{\partial R}{\partial \psi}\,s
\end{bmatrix},
\qquad
\frac{\partial R}{\partial \phi} = R_z R_y \frac{\partial R_x}{\partial \phi},\quad
\frac{\partial R}{\partial \theta} = R_z \frac{\partial R_y}{\partial \theta} R_x,\quad
\frac{\partial R}{\partial \psi} = \frac{\partial R_z}{\partial \psi} R_y R_x
$$

$$
F_{\Theta\Theta} = \frac{\partial (E\,\omega)}{\partial \Theta} =
\begin{bmatrix}
(\omega_y c_\phi - \omega_z s_\phi)\,t_\theta & (\omega_y s_\phi + \omega_z c_\phi) / c_\theta^2 & 0 \\
-\omega_y s_\phi - \omega_z c_\phi & 0 & 0 \\
(\omega_y c_\phi - \omega_z s_\phi) / c_\theta & (\omega_y s_\phi + \omega_z c_\phi)\,s_\theta / c_\theta^2 & 0
\end{bmatrix}
$$

`ekf.cpp` writes these entries out element by element. The unit tests check them against finite differences of $f$.

$Q$ is the process noise per second (the same for all filters):

$$
Q = \mathrm{diag}(\underbrace{0.1,\ 0.1,\ 0.1}_{p\ [m^2/s]},\ \underbrace{0.05,\ 0.05,\ 0.05}_{\Theta\ [rad^2/s]},\ \underbrace{1,\ 1,\ 1}_{v\ [m^2/s^3]})
$$

## GNSS Update

The measurement function is linear, $g(x) = p$, so its Jacobian is

$$
G = \frac{\partial g}{\partial x} = \begin{bmatrix} I & 0 & 0 \end{bmatrix}
$$

$$
\begin{aligned}
K &= P\,G^T\,(G\,P\,G^T + R_{gnss})^{-1} \\
x &= x + K\,(y - g(x)) \\
P &= (I - K G)\,P\,(I - K G)^T + K\,R_{gnss}\,K^T \quad \text{(Joseph form)}
\end{aligned}
$$

Roll and yaw are wrapped to $[-\pi, \pi]$ after the update. Because $g$ is linear, the update is the same as in the LKF. The orientation and velocity are corrected through their correlation with the position in $P$, which comes from $F$.

$R_{gnss}$ is the covariance reported by the receiver (`NavSatFix.position_covariance`) when it is known, otherwise the default:

$$
R_{gnss} = \mathrm{diag}(2,\ 2,\ 4)\ [m^2]
$$

## Notes

- $E$ and $F_{\Theta\Theta}$ contain $1 / \cos\theta$: the euler angle model is singular at pitch = ±90° (gimbal lock). Ground vehicles stay far from it; the ESKF avoids it with a quaternion.
- The IMU acceleration must be given without gravity. The ROS 2 node subtracts $g = 9.81$ from $a_z$, which assumes a level vehicle.
- The velocity is integrated in the body frame ($v' = v + a\,\Delta t$), without the centripetal term $\omega \times v$.

## Interface

- `predict(u, dt)`: prediction with the IMU input and the time since the previous prediction.
- `update(y)` / `update(y, R)`: GNSS update with the default or the given covariance.
- `get_state()`, `get_covariance()`: $x$ and $P$.

## References

- D. Simon, *Optimal State Estimation: Kalman, H∞, and Nonlinear Approaches*, Wiley, 2006.
- S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005.
