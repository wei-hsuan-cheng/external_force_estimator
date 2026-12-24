# Momentum Disturbance Kalman Filter

`MomentumDkfController` estimates the external joint torque of a fixed-base arm with a linear Kalman filter on the generalized momentum [1, 2, 3], and the end-effector wrench that explains it, with the standard deviation of both.
It uses the same model, inputs and wrench projection as the [momentum observer](momentum_observer.md), and needs no joint acceleration either.
The implementation is [momentum_dkf_estimator.cpp](../src/momentum_dkf_estimator.cpp) and [momentum_kalman_filter.cpp](../src/momentum_kalman_filter.cpp); the derivations are in [math/](math/README.md), part [3](math/03_momentum_dkf.md).

![Block diagram of the momentum DKF](figures/momentum_dkf.svg)

The inputs $y$ and $u$ come from the joint states ([block diagram](math/01_momentum_model.md)); the filter is drawn as its continuous-time equivalent.


## Model

As in the momentum observer, with $p = M(q)\dot q$ and the motor torque $\tau_m$,

$$
\dot p = u + d, \qquad u = \tau_m - \beta(q,\dot q), \qquad \beta = g(q) - C(q,\dot q)^T\dot q + \tau_f(q,\dot q)
$$

where $d = \tau_{ext}$ is the external joint torque.
The filter appends $d$ to the state and models it as a random walk, a prior and not an assumption of a constant contact:

$$
z = \begin{bmatrix} p \\ d \end{bmatrix}, \qquad \dot p = u + G d + w_p, \qquad \dot d = w_d, \qquad y = p + \nu
$$

with $G = I_n$, the white noises $w_p$ and $w_d$ of spectral densities $S_p$ (`momentumProcessNoise`) and $S_d$ (`disturbanceProcessNoise`), and the momentum measurement noise $\nu$ of covariance $R$.
$S_p$ is torque noise and model error that the disturbance should not explain; $S_d$ is how fast the external torque may change.
The filter is linear: $M$, $\beta$ and the measured momentum $y = M(q)\bar v$ come from the measured state, as in the momentum observer, and enter as known inputs.

[momentum_kalman_filter.hpp](../include/external_force_estimator/momentum_kalman_filter.hpp) takes any $G \in \mathbb{R}^{n \times m}$: the [momentum wrench KF](momentum_wrench_kf.md) estimates the wrench directly with $G = J^T$.


## Discretization

Over an update of period $h$, the input $u$ and $G$ are the averages of the two samples (trapezoidal rule, as the momentum observer integrates), and

$$
A = \begin{bmatrix} I_n & hG \\ 0 & I_m \end{bmatrix}, \qquad
Q = \begin{bmatrix} hS_p + \frac{h^3}{3} G S_d G^T & \frac{h^2}{2} G S_d \\ \frac{h^2}{2} S_d G^T & hS_d \end{bmatrix}
$$

is the exact covariance of the continuous noises over the period for a constant $G$.
The measurement covariance follows the velocity noise through the mass matrix:

$$
R = \mathrm{diag}(\sigma_p^2) + M(q)\,\mathrm{diag}(\sigma_v^2)\,M(q)
$$

with $\sigma_p$ `momentumMeasurementStdDev` and $\sigma_v$ `velocityStdDev`.

Per update:

1. Low-pass the joint velocity and evaluate $M$, $\beta$, $J$ and $p$ at the measured state, as in the momentum observer.
2. Predict: $\hat z^- = A\hat z + [h\bar u; 0]$, $P^- = APA^T + Q$.
3. Update with the innovation $e = y - \hat p^-$, $S = P^-_{pp} + R$ (LDLT, rejected if not positive definite), $K = P^-H^TS^{-1}$, $\hat z = \hat z^- + Ke$, and the Joseph form $P = (I - KH)P^-(I - KH)^T + KRK^T$, symmetrized and checked to be finite.
4. The normalized innovation squared $e^TS^{-1}e$ is a diagnostic: its mean is $n$ when the noise model is right.

At activation, $\hat p$ is the measured momentum, $\hat d = 0$, and $P = \mathrm{blkdiag}(R, \mathrm{diag}(\sigma_{d,0}^2))$ with $\sigma_{d,0}$ `initialDisturbanceStdDev`.


## Bandwidth and Noise

With $S_p = 0$ and a constant $R$, the steady-state filter is, per joint, a second-order Butterworth low-pass of the external torque,

$$
\frac{\hat d}{d} = \frac{\omega_n^2}{s^2 + \sqrt{2}\,\omega_n s + \omega_n^2}, \qquad \omega_n = \left(\frac{S_d}{R\,h}\right)^{1/4}
$$

($Rh$ is the spectral density of the measurement noise), with a 10–90 % rise time of about $2.2/\omega_n$, as a momentum observer of gain $K_O = \omega_n$, and 4.3 % overshoot.
For example, $\sigma_p = 10^{-3}$ N m s at 1 kHz and $S_d = 0.1$ give $\omega_n = 100$ rad/s.
Any $S_p > 0$ makes the filter attribute part of a change to the momentum noise, and slows the estimate a lot; $S_p = 0$ is the default.

The two estimators differ most in how the noise passes.
With $\nu$ the momentum noise and $n_u$ the noise of the input $u$ (torque and model noise), the momentum observer gives

$$
r = \frac{K_O}{s + K_O}\,(d - n_u) + \frac{K_O\,s}{s + K_O}\,\nu
$$

and the filter

$$
\hat d = \frac{\omega_n^2}{s^2 + \sqrt{2}\,\omega_n s + \omega_n^2}\,(d - n_u + s\,\nu)
$$

The observer passes high-frequency momentum noise at the gain $K_O$, and the input noise at a first-order roll-off; the filter rolls both off once more.
At the same bandwidth the filter's estimate is therefore smoother, and at the same noise it is faster; the [UR5 benchmark](../benchmark/README.md) measures both.


## Wrench and Uncertainty

The wrench is the damped weighted least-squares projection of $\hat d$, the same as for the momentum observer ([wrench_projection.cpp](../src/wrench_projection.cpp)), $\hat W = \mathcal{A}\hat d$ with $\mathcal{A} = (JR_\tau^{-1}J^T + \lambda^2 I_6)^{-1}JR_\tau^{-1}$, and with the same validity test.
The filter's covariance of $\hat d$, $P_{dd}$, gives the standard deviations

$$
\sigma_{\tau_{ext}} = \sqrt{\mathrm{diag}\,P_{dd}}, \qquad \sigma_W = \sqrt{\mathrm{diag}\left(\mathcal{A}P_{dd}\mathcal{A}^T\right)}
$$

They are the uncertainty under the filter's noise model only: a model error, a torque bias or a contact away from the end effector is not in them.


## Configuration

The parameters are those of the momentum observer, without `observerGains`, plus:

| Parameter | Meaning | Default |
| --- | --- | --- |
| `disturbanceProcessNoise` | $S_d$ per joint [(N m)² / s], the bandwidth | 1.6e-4 (20 rad/s at the default $R$, 1 kHz) |
| `momentumProcessNoise` | $S_p$ per joint [(N m)² s] | 0 |
| `momentumMeasurementStdDev` | $\sigma_p$ per joint [N m s] | 1e-3 |
| `velocityStdDev` | $\sigma_v$ per joint [rad/s] | 0 |
| `initialDisturbanceStdDev` | $\sigma_{d,0}$ per joint [N m] | 1 |

The schema is [config/momentum_dkf_parameter.yaml](../config/momentum_dkf_parameter.yaml).
To match a momentum observer of gain $K_O$, keep $\sigma_p$, $\sigma_v = 0$ and $S_p = 0$, and set $S_d = K_O^4\,\sigma_p^2\,h$.
To tune from measured noise instead, set $\sigma_v$ and $S_p$ to the sensor and model noise, and raise $S_d$ until the response is fast enough; the bandwidth then also depends on $M(q)$ and $S_p$, and the normalized innovation squared tells how well the noise model fits.

Next to the interfaces of every estimator, the controller exports `wrench_std.force.{x,y,z}`, `wrench_std.torque.{x,y,z}`, `diagnostics.normalized_innovation_squared`, `diagnostics.step_probability` and `diagnostics.ramp_probability` (0 for the DKF) and `external_torque_std.<joint>`.


## References

1. A. Wahrburg, E. Morara, G. Cesari, B. Matthias and H. Ding, "Cartesian contact force estimation for robotic manipulators using Kalman filters and the generalized momentum," in *Proc. IEEE International Conference on Automation Science and Engineering (CASE)*, 2015.
2. J. Hu and R. Xiong, "Contact force estimation for robot manipulator using semiparametric model and disturbance Kalman filter," *IEEE Transactions on Industrial Electronics*, vol. 65, no. 4, pp. 3365–3375, 2018.
3. S. Mamedov and S. Mikhel, "Practical aspects of model-based collision detection," *Frontiers in Robotics and AI*, vol. 7, 2020.
