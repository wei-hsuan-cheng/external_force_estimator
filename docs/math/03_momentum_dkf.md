# 3. Momentum Disturbance Kalman Filter

The momentum disturbance Kalman filter (DKF) [1, 2, 3] appends the external joint torque to the state of the [momentum model](01_momentum_model.md) as a random walk, and estimates both with a linear Kalman filter.
Implementation: [momentum_kalman_filter.cpp](../../src/momentum_kalman_filter.cpp) and [momentum_dkf_estimator.cpp](../../src/momentum_dkf_estimator.cpp); usage: [momentum_dkf.md](../momentum_dkf.md).

![Block diagram of the momentum DKF](../figures/momentum_dkf.svg)

Drawn as its continuous-time equivalent: the prediction integrates the momentum model, and the innovation $e$ corrects the momentum and drives the disturbance through the Kalman gains; the code runs the discrete recursion below.


## State-Space Model

With the disturbance $d = \tau_{ext}$, the state $z = [p; d]$ and the known input $u$,

$$
\dot z = \begin{bmatrix} 0 & G \\ 0 & 0 \end{bmatrix} z + \begin{bmatrix} I_n \\ 0 \end{bmatrix} u + \begin{bmatrix} w_p \\ w_d \end{bmatrix}, \qquad y = \begin{bmatrix} I_n & 0 \end{bmatrix} z + \nu
$$

with $G = I_n$, white process noises of spectral densities $S_p$ (`momentumProcessNoise`) and $S_d$ (`disturbanceProcessNoise`), diagonal, and the measurement noise $\nu$ of covariance $R$ per sample.
The random walk is a prior on how fast the external torque may change, not an assumption that it is constant; $S_p$ is the torque and model noise that the disturbance should not explain.
The filter code takes any $G \in \mathbb{R}^{n\times m}$; the [wrench KF](04_momentum_wrench_kf.md) uses $G = J_W^T$.


## Exact Discretization

Over an update of period $h$, with $u$ and $G$ averaged over the two samples (the trapezoidal rule of the momentum observer),

$$
A = \begin{bmatrix} I_n & hG \\ 0 & I_m \end{bmatrix}, \qquad b = \begin{bmatrix} h\bar u \\ 0 \end{bmatrix}, \qquad Q = \begin{bmatrix} hS_p + \frac{h^3}{3}GS_dG^T & \frac{h^2}{2}GS_d \\ \frac{h^2}{2}S_dG^T & hS_d \end{bmatrix}
$$

$A$, $b$ and $Q$ are exact for a constant $G$ and $u$ over the period.

<details>
<summary>Derivation</summary>

The continuous state matrix $F = \begin{bmatrix} 0 & G \\ 0 & 0 \end{bmatrix}$ is nilpotent, $F^2 = 0$, so $e^{Fs} = I + Fs = \begin{bmatrix} I & sG \\ 0 & I \end{bmatrix}$ and $A = e^{Fh}$.
The input enters through $\int_0^h e^{Fs}\begin{bmatrix} I \\ 0 \end{bmatrix}ds\,\bar u = \begin{bmatrix} h\bar u \\ 0 \end{bmatrix}$.
The process noise covariance over the period is $Q = \int_0^h e^{Fs}\,\mathrm{blkdiag}(S_p, S_d)\,e^{F^Ts}\,ds$, with the integrand

$$
\begin{bmatrix} I & sG \\ 0 & I \end{bmatrix}\begin{bmatrix} S_p & 0 \\ 0 & S_d \end{bmatrix}\begin{bmatrix} I & 0 \\ sG^T & I \end{bmatrix} = \begin{bmatrix} S_p + s^2 GS_dG^T & sGS_d \\ sS_dG^T & S_d \end{bmatrix}
$$

whose integral over $[0, h]$ is $Q$.

</details>


## Measurement Covariance

The measured momentum $y = M(q)\,\bar v$ carries the noise of the filtered velocity through the mass matrix, so

$$
R = \mathrm{diag}(\sigma_p^2) + M(q)\,\mathrm{diag}(\sigma_v^2)\,M(q)
$$

with $\sigma_p$ (`momentumMeasurementStdDev`) a floor for every other momentum noise and $\sigma_v$ (`velocityStdDev`) the velocity noise.
A velocity error $\delta\bar v$ makes the momentum error $M\delta\bar v$, of covariance $M\,\mathrm{diag}(\sigma_v^2)\,M^T$, and $M$ is symmetric.
The velocity filter makes this noise colored; the filter takes it as white.


## Filter Recursion

Per update, with $H = [I_n\ 0]$:

1. Predict: $\hat z^- = A\hat z + b$, $P^- = APA^T + Q$.
2. Innovation: $e = y - \hat p^-$, $S = HP^-H^T + R = P^-_{pp} + R$, factored by LDLT and rejected if not positive definite.
3. Gain and update: $K = P^-H^TS^{-1}$, $\hat z = \hat z^- + Ke$.
4. Covariance in the Joseph form, $P = (I - KH)\,P^-(I - KH)^T + KRK^T$, which stays symmetric and positive semidefinite for any gain, then symmetrized and checked to be finite.
5. The normalized innovation squared $e^TS^{-1}e$: under the noise model, $e \sim \mathcal{N}(0, S)$ and it is $\chi^2_n$-distributed with mean $n$.

At activation, $\hat p$ is the measured momentum, $\hat d = 0$, and $P = \mathrm{blkdiag}(R, \mathrm{diag}(\sigma_{d,0}^2))$ with $\sigma_{d,0}$ `initialDisturbanceStdDev`.


## Steady State: a Butterworth Low-Pass

At a fixed configuration with $G = I$, $S_d = s_d I$, $S_p = 0$ and $R = r I$, the filter splits into $n$ copies of the same two-state filter.
Its steady state estimates the external torque with

$$
\frac{\hat d(s)}{d(s)} = \frac{\omega_n^2}{s^2 + \sqrt 2\,\omega_n s + \omega_n^2}, \qquad \omega_n = \left(\frac{s_d}{r\,h}\right)^{1/4}
$$

a second-order Butterworth low-pass ($rh$ is the spectral density of the measurement noise).
Its step response rises from 10 to 90 % in about $2.16/\omega_n$, close to the $2.2/K$ of a momentum observer of gain $K = \omega_n$, and overshoots by $e^{-\pi} = 4.3\ \%$.
A ramp $\dot d = a$ is followed with the lag error $\sqrt 2\,a/\omega_n$, against $a/K$ for the momentum observer.
For example, $\sigma_p = 10^{-3}$ N m s at 1 kHz and $s_d = 0.1$ (N m)²/s give $\omega_n = 100$ rad/s.

<details>
<summary>Derivation</summary>

Per joint, the continuous model is $\dot p = d + u$, $\dot d = w_d$, $y = p + \nu$, with $\nu$ of spectral density $r_c = rh$.
The steady-state covariance $P = \begin{bmatrix} a & b \\ b & c \end{bmatrix}$ solves the Riccati equation $FP + PF^T + \mathrm{diag}(0, s_d) - PH^TH P/r_c = 0$ with $F = \begin{bmatrix} 0 & 1 \\ 0 & 0 \end{bmatrix}$ and $H = [1\ 0]$:

$$
2b - \frac{a^2}{r_c} = 0, \qquad c - \frac{ab}{r_c} = 0, \qquad s_d - \frac{b^2}{r_c} = 0
$$

so $b = \sqrt{s_d r_c}$ and $a = \sqrt{2br_c}$.
The gain $K = PH^T/r_c = [k_1; k_2]$ has $k_2 = b/r_c = \sqrt{s_d/r_c} = \omega_n^2$ and $k_1 = a/r_c = \sqrt{2k_2} = \sqrt 2\,\omega_n$.
The estimator $\dot{\hat p} = \hat d + u + k_1(y - \hat p)$, $\dot{\hat d} = k_2(y - \hat p)$ with the innovation $\varepsilon = y - \hat p$ gives $(s + k_1)\,\varepsilon = d - \hat d$ and $s\hat d = k_2\varepsilon$, so

$$
\frac{\hat d}{d} = \frac{k_2}{s^2 + k_1 s + k_2}
$$

For the ramp $d = a/s^2$, the error $d - \hat d = \frac{s^2 + k_1 s}{s^2 + k_1 s + k_2}\,d$ tends to $k_1 a/k_2 = \sqrt 2\,a/\omega_n$ (final value theorem).
The 10–90 % rise time of a second-order system of damping ratio $\zeta = 1/\sqrt 2$ is about $(1 - 0.417\zeta + 2.917\zeta^2)/\omega_n = 2.16/\omega_n$, and its overshoot $e^{-\pi\zeta/\sqrt{1 - \zeta^2}} = e^{-\pi}$.

</details>


## Momentum Process Noise

Any $S_p = s_p I > 0$ keeps $\omega_n$ but raises the damping:

$$
\frac{\hat d}{d} = \frac{\omega_n^2}{s^2 + 2\zeta\omega_n s + \omega_n^2}, \qquad \zeta = \sqrt{\frac{1}{2} + \frac{s_p}{4\,\omega_n^2\,r\,h}}
$$

The filter attributes part of every momentum change to the process noise, and the overdamped estimate rises more slowly at the same $\omega_n$.

<details>
<summary>Derivation</summary>

With $\mathrm{diag}(s_p, s_d)$ in the Riccati equation, the first equation becomes $2b + s_p - a^2/r_c = 0$, and the others are unchanged.
So $k_2 = \omega_n^2$ as before, and $k_1 = a/r_c = \sqrt{(2b + s_p)/r_c} = \sqrt{2\omega_n^2 + s_p/r_c}$, that is $2\zeta\omega_n = k_1$.

</details>


## Noise

With the momentum noise $\nu$ and the input noise $n_u$, the steady filter gives

$$
\hat d = \frac{\omega_n^2}{s^2 + \sqrt 2\,\omega_n s + \omega_n^2}\left(d - n_u + s\,\nu\right)
$$

Unlike the momentum observer, which passes $\nu$ at the gain $K$ at high frequency ([part 2](02_momentum_observer.md#noise)), the filter rolls the momentum noise off.
For white noises of variances $\sigma_\nu^2$ and $\sigma_u^2$ per sample, each joint's estimate has the standard deviations

$$
\sigma_{\hat d} = \sigma_\nu\sqrt{\frac{h\,\omega_n^3}{2\sqrt 2}} \quad \text{(momentum noise)}, \qquad \sigma_{\hat d} = \sigma_u\sqrt{\frac{h\,\omega_n}{2\sqrt 2}} \quad \text{(input noise)}
$$

growing with $\omega_n^{3/2}$ and $\omega_n^{1/2}$: doubling the bandwidth multiplies the noise by 2.8 and 1.4, against 2 for the momentum observer's momentum noise.
At the same bandwidth the filter is quieter than the observer when $\sigma_\nu\sqrt{h\,\omega_n^3/(2\sqrt 2)} < K\sigma_\nu$, that is $h\,\omega_n < 2\sqrt 2$, which holds well below the sampling rate.

<details>
<summary>Derivation</summary>

With $y = p + \nu$ and the input $u + n_u$ in the derivation of the steady state, $(s + k_1)\,\varepsilon = d - n_u + s\nu - \hat d$, which gives the transfer function above.
For $G(s) = b_1 s/(s^2 + a_1 s + a_0)$ and unit white noise, $\int_{-\infty}^{\infty}\lvert G(j\omega)\rvert^2 d\omega/2\pi = b_1^2/(2a_1)$; for $G(s) = b_0/(s^2 + a_1 s + a_0)$ it is $b_0^2/(2a_0a_1)$.
With $b_1 = b_0 = \omega_n^2$, $a_1 = \sqrt 2\,\omega_n$ and $a_0 = \omega_n^2$, these are $\omega_n^3/(2\sqrt 2)$ and $\omega_n/(2\sqrt 2)$, and a white noise of variance $\sigma^2$ per sample has the spectral density $\sigma^2 h$.

</details>


## Anisotropic Noise Models

With a general $S_d$ and $R$ (for example $\sigma_v > 0$, which makes $R$ follow $M(q)^2$), and $S_p = 0$, the change of coordinates $p' = R^{-1/2}p$, $d' = R^{-1/2}d$ makes the measurement noise isotropic.
The filter then splits along the eigenvectors of $R^{-1/2}S_dR^{-1/2}$, each a Butterworth low-pass with

$$
\omega_i = \left(\frac{\lambda_i\left(R^{-1/2}S_dR^{-1/2}\right)}{h}\right)^{1/4}
$$

When the $\omega_i$ differ, a step of $\tau_{ext}$ along one direction settles at different speeds along the eigenvectors it spans, and the estimate leaves the direction of the step during the transient; [part 4](04_momentum_wrench_kf.md#cross-axis-transients) works this out for the wrench KF.
With $S_d = s_dI$ and $R = rI$, as in the default tuning, every $\omega_i$ is the same.

<details>
<summary>Derivation</summary>

With $T = R^{-1/2}$, the model $\dot p = u + d$, $\dot d = w_d$, $y = p + \nu$ becomes $\dot p' = Tu + d'$, $\dot d' = Tw_d$, $y' = Ty = p' + T\nu$, with the measurement noise covariance $TRT^T = I$ and the disturbance noise density $TS_dT^T$.
In the eigenbasis $V$ of $TS_dT^T$ (orthogonal, so the measurement noise stays $I$), every coordinate is the scalar filter above with $s_d = \lambda_i$ and $r = 1$.

</details>


## Wrench and Uncertainty

The wrench is the damped weighted least-squares projection of $\hat d$, as for the momentum observer ([part 2](02_momentum_observer.md#wrench-by-damped-weighted-least-squares)): $\hat W = \mathcal{A}\hat d$ with $\mathcal{A} = \left(J\Sigma_\tau^{-1}J^T + \lambda^2I_6\right)^{-1}J\Sigma_\tau^{-1}$.
The filter's covariance $P_{dd}$ of $\hat d$ propagates to

$$
\sigma_{\tau_{ext}} = \sqrt{\mathrm{diag}\,P_{dd}}, \qquad \sigma_W = \sqrt{\mathrm{diag}\left(\mathcal{A}P_{dd}\mathcal{A}^T\right)}
$$

These are uncertainties under the filter's noise model only: a model error, a torque bias or a contact away from the end effector is not in them.


## References

1. A. Wahrburg, E. Morara, G. Cesari, B. Matthias and H. Ding, "Cartesian contact force estimation for robotic manipulators using Kalman filters and the generalized momentum," in *Proc. IEEE International Conference on Automation Science and Engineering (CASE)*, 2015.
2. J. Hu and R. Xiong, "Contact force estimation for robot manipulator using semiparametric model and disturbance Kalman filter," *IEEE Transactions on Industrial Electronics*, vol. 65, no. 4, pp. 3365–3375, 2018.
3. S. Mamedov and S. Mikhel, "Practical aspects of model-based collision detection," *Frontiers in Robotics and AI*, vol. 7, 2020.
