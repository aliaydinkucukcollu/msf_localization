# Unscented Kalman Filter (UKF)

Implementation: `include/filters/ukf.hpp`, `src/filters/ukf.cpp`, motion model in `include/filters/motion_model.hpp`.

The UKF uses the same nonlinear motion model as the EKF (see `ekf_math.md`), but it does not linearize it. It propagates a set of deterministically chosen sample points (sigma points) through the model and computes the mean and covariance from them (unscented transform). No Jacobian is needed, and the mean and covariance are captured to second order.

## State and Inputs

| | Symbol | Description |
|---|---|---|
| State | $x = [p,\ \Theta,\ v] \in \mathbb{R}^n,\ n = 9$ | $p = [x, y, z]$ position in `map`, $\Theta = [\phi, \theta, \psi]$ roll, pitch, yaw, $v = [v_x, v_y, v_z]$ velocity in `base_link` |
| IMU input | $u = [a,\ \omega] \in \mathbb{R}^6$ | body frame linear acceleration (gravity removed) and angular velocity |
| GNSS measurement | $y \in \mathbb{R}^3$ | ENU position in `map` |

Motion model $f(x, u)$ (`motion_model::propagate`, the same as for the EKF):

$$
\begin{aligned}
p' &= p + R(\Theta)\,v\,\Delta t + \tfrac{1}{2}\,R(\Theta)\,a\,\Delta t^2 \\
\Theta' &= \Theta + E(\phi, \theta)\,\omega\,\Delta t \\
v' &= v + a\,\Delta t
\end{aligned}
$$

Measurement function: $h(x) = p$.

## Sigma Points and Weights

Scaled unscented transform with the parameters $\alpha$, $\beta$, $\kappa$ (constructor arguments, defaults $\alpha = 1$, $\beta = 2$, $\kappa = 0$):

$$
\lambda = \alpha^2\,(n + \kappa) - n
$$

$2n + 1 = 19$ sigma points around the estimate $x$, with $L$ the lower Cholesky factor of $(n + \lambda)\,P$ ($L L^T = (n + \lambda)\,P$) and $L_i$ its $i$-th column:

$$
\mathcal{X}_0 = x, \qquad
\mathcal{X}_i = x + L_i, \qquad
\mathcal{X}_{n+i} = x - L_i, \qquad i = 1 \dots n
$$

Weights of the mean ($W^m$) and the covariance ($W^c$):

$$
W^m_0 = \frac{\lambda}{n + \lambda}, \qquad
W^c_0 = \frac{\lambda}{n + \lambda} + (1 - \alpha^2 + \beta), \qquad
W^m_i = W^c_i = \frac{1}{2\,(n + \lambda)}
$$

With the defaults, $\lambda = 0$: the sigma points lie at $\pm\sqrt{9}\,\sigma = \pm 3\,\sigma$ along the columns of the Cholesky factor, $W^m_0 = 0$, $W^c_0 = 2$ and $W_i = 1/18$. $\beta = 2$ is optimal for Gaussian distributions. A smaller $\alpha$ keeps the sigma points closer to the mean.

If round-off makes $P$ lose positive definiteness, the Cholesky factorization is retried with a small diagonal jitter ($10^{-9}$ of the largest diagonal entry, growing ×10, up to 6 times). As a last resort, the square root of the diagonal is used.

### Angles

Averaging and subtracting angles has to respect the $\pm\pi$ boundary:

- mean: circular mean of the angles $k = \phi, \theta, \psi$,
  $\bar{x}_k = \operatorname{atan2}\left(\sum_i W^m_i \sin \mathcal{X}_{k,i},\ \sum_i W^m_i \cos \mathcal{X}_{k,i}\right)$
- residual: angle differences are wrapped to $[-\pi, \pi]$, written $\ominus$ below.

## Prediction

$$
\begin{aligned}
\mathcal{Y}_i &= f(\mathcal{X}_i, u) \\
x' &= \textstyle\sum_i W^m_i\,\mathcal{Y}_i \quad \text{(circular mean for the angles)} \\
P' &= \textstyle\sum_i W^c_i\,(\mathcal{Y}_i \ominus x')(\mathcal{Y}_i \ominus x')^T + Q\,\Delta t
\end{aligned}
$$

$Q$ is the process noise per second (the same for all filters):

$$
Q = \mathrm{diag}(\underbrace{0.1,\ 0.1,\ 0.1}_{p\ [m^2/s]},\ \underbrace{0.05,\ 0.05,\ 0.05}_{\Theta\ [rad^2/s]},\ \underbrace{1,\ 1,\ 1}_{v\ [m^2/s^3]})
$$

## GNSS Update

New sigma points $\mathcal{X}_i$ are drawn from the predicted $(x, P)$:

$$
\begin{aligned}
\mathcal{Z}_i &= h(\mathcal{X}_i) \\
z &= \textstyle\sum_i W^m_i\,\mathcal{Z}_i \\
S &= \textstyle\sum_i W^c_i\,(\mathcal{Z}_i - z)(\mathcal{Z}_i - z)^T + R_{gnss} \\
P_{xz} &= \textstyle\sum_i W^c_i\,(\mathcal{X}_i \ominus x)(\mathcal{Z}_i - z)^T \\
K &= P_{xz}\,S^{-1} \\
x &= x + K\,(y - z) \\
P &= P - K\,S\,K^T
\end{aligned}
$$

Roll and yaw are wrapped to $[-\pi, \pi]$ after the update. $P$ is symmetrized after the prediction and the update.

$h$ is linear, so the unscented update gives exactly the same result as the linear Kalman update (checked by the unit tests).

$R_{gnss}$ is the covariance reported by the receiver (`NavSatFix.position_covariance`) when it is known, otherwise the default:

$$
R_{gnss} = \mathrm{diag}(2,\ 2,\ 4)\ [m^2]
$$

## Notes

- Compared to the EKF, the predicted mean includes the second-order effect of the uncertainty. With a large orientation variance $\sigma^2$, the mean forward displacement is shortened by about $1 - \sigma^2 / 2$ ($\mathbb{E}[\cos\theta] < 1$), independent of $\alpha$. Roll and pitch are barely observable from GNSS positions, so with the default $Q$ their variance stays large. The UKF then estimates a lower speed and a drifting yaw than a filter that ignores this effect, while the GNSS updates keep the position on track. A smaller orientation process noise reduces the effect.
- Sigma points of pitch near ±90° reach the singularity of $E$, like the EKF.
- One prediction propagates 19 sigma points through $f$, and both prediction and update need a Cholesky factorization, which makes it the most expensive filter of the library.

## Interface

- `UnscentedKalmanFilter(x0, P0, alpha = 1.0, beta = 2.0, kappa = 0.0)`: throws `std::invalid_argument` if $\alpha \le 0$ or $n + \lambda \le 0$.
- `predict(u, dt)`: prediction with the IMU input and the time since the previous prediction.
- `update(y)` / `update(y, R)`: GNSS update with the default or the given covariance.
- `get_state()`, `get_covariance()`: $x$ and $P$.

## References

- S. J. Julier, J. K. Uhlmann, *Unscented Filtering and Nonlinear Estimation*, Proceedings of the IEEE, 2004.
- E. A. Wan, R. van der Merwe, *The Unscented Kalman Filter for Nonlinear Estimation*, IEEE AS-SPCC, 2000.
