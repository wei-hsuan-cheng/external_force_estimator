# 5. Comparison

The three estimators observe the same momentum equation ([part 1](01_momentum_model.md)) and differ in how they filter it.
This part puts their responses side by side, gives the rules that match their tunings, and the noise analysis the [benchmark](../../benchmark/README.md) uses.


## Responses

At a fixed configuration, with equal gains or isotropic noise models:

| | Momentum observer | DKF | Wrench KF |
| --- | --- | --- | --- |
| State | $r \in \mathbb{R}^n$ (and the integral) | $[p; d] \in \mathbb{R}^{2n}$ | $[p; F] \in \mathbb{R}^{n+6}$ |
| $\hat d / d$ | $\dfrac{K}{s + K}$ | $\dfrac{\omega_n^2}{s^2 + \sqrt 2\,\omega_n s + \omega_n^2}$ | the same, per joint direction, $\omega_i$ |
| Momentum noise $\nu$ passes as | $\dfrac{Ks}{s + K} \to K$ | $\dfrac{\omega_n^2 s}{s^2 + \sqrt 2\,\omega_n s + \omega_n^2} \to 0$ | the same, per direction |
| 10–90 % rise of a step | $2.2/K$, no overshoot | $2.16/\omega_n$, 4.3 % overshoot | per direction |
| Lag error on a ramp $\dot d = a$ | $a/K$ | $\sqrt 2\,a/\omega_n$ | none for a constant world wrench |
| Wrench | damped least squares of $r$ | damped least squares of $\hat d$ | the state |
| Uncertainty | none | $P_{dd}$, propagated | $P_{FF}$ |

Derivations: [part 2](02_momentum_observer.md#response), [part 3](03_momentum_dkf.md#steady-state-a-butterworth-low-pass), [part 4](04_momentum_wrench_kf.md#bandwidth-per-joint-direction).


## Matching the Tunings

With $\sigma_v = 0$, $S_p = 0$ and the momentum noise floor $\sigma_p$, the three have the same bandwidth $\omega_n$ when

$$
K_O = \omega_n I, \qquad S_d = \omega_n^4\,\sigma_p^2\,h\,I, \qquad S_F = \omega_n^4\,\sigma_p^2\,h\,\left(J_WJ_W^T\right)^{-1}
$$

The last holds at one configuration only, and a diagonal $S_F$ can match it only on average ([part 4](04_momentum_wrench_kf.md#equivalence-with-the-dkf)).


## Noise

For white momentum noise of standard deviation $\sigma_\nu$ and input noise $\sigma_u$ per sample, each joint's estimate has, to leading order,

| | Momentum noise | Input noise |
| --- | --- | --- |
| Momentum observer | $K\sigma_\nu$ | $\sigma_u\sqrt{Kh/2}$ |
| DKF | $\sigma_\nu\sqrt{h\,\omega_n^3/(2\sqrt 2)}$ | $\sigma_u\sqrt{h\,\omega_n/(2\sqrt 2)}$ |

At the same bandwidth $K = \omega_n$, the DKF passes less momentum noise whenever $h\,\omega_n < 2\sqrt 2$, and about the same input noise.
The wrench filter has the DKF's terms along each joint direction, with its own $\omega_i$.

The velocity filter of cutoff $\omega_c = 2\pi f_c$ shapes the velocity part of the momentum noise before any estimator.
For the momentum observer, with the velocity noise $\sigma_v$ and a constant $M$,

$$
r \ni \frac{K s}{(s + K)(1 + s/\omega_c)}\,M\,\delta v, \qquad \sigma_r^2 = \frac{K^2\,\omega_c^2}{2\,(\omega_c + K)}\,h\,\sigma_v^2\,\left(M^2\right)_{ii}
$$

so a cutoff near the observer's bandwidth adds the second pole that the DKF has, at the price of the delay $1/\omega_c$ between the momentum and the torque ([part 1](01_momentum_model.md#velocity-filter)).

<details>
<summary>Derivation</summary>

The filtered velocity noise is $\delta\bar v = \delta v/(1 + s/\omega_c)$, and the momentum noise $\nu = M\delta\bar v$ enters the residual as $Ks\,\nu/(s + K)$ ([part 2](02_momentum_observer.md#noise)).
With $(s + K)(1 + s/\omega_c) = (s^2 + (\omega_c + K)\,s + K\omega_c)/\omega_c$, the transfer function is $b_1 s/(s^2 + a_1 s + a_0)$ with $b_1 = K\omega_c$ and $a_1 = \omega_c + K$, whose noise bandwidth is $b_1^2/(2a_1)$.
A white velocity noise of variance $\sigma_v^2$ per sample has the density $\sigma_v^2 h$.
For $\omega_c \gg K$ this is $K^2\,(\omega_c h/2)\,\sigma_v^2$, $K^2$ times the variance of the filtered velocity noise, $\sigma_v^2\,\alpha/(2 - \alpha) \approx \sigma_v^2\,\omega_c h/2$.

</details>


## Noise Analysis at a Fixed Configuration

The benchmark compares the Kalman filters' noise with a linear model at one configuration: the steady-state filter under its own noise model, driven by the noise that is actually there.
With the filter's steady-state gain $K_\infty$ (from $A$, $Q$, $R$ of [part 3](03_momentum_dkf.md#exact-discretization)), the estimation error follows

$$
e_{k+1} = \Phi\,e_k - \left(I - K_\infty H\right)\begin{bmatrix} h\,n_u \\ 0 \end{bmatrix} - K_\infty\,\nu, \qquad \Phi = \left(I - K_\infty H\right)A
$$

and its steady covariance solves the discrete Lyapunov equation

$$
\Sigma = \Phi\,\Sigma\,\Phi^T + \left(I - K_\infty H\right)\begin{bmatrix} h^2\Sigma_u & 0 \\ 0 & 0 \end{bmatrix}\left(I - K_\infty H\right)^T + K_\infty\,R_{true}\,K_\infty^T
$$

for a constant external torque, with the true input noise $\Sigma_u$ and momentum noise $R_{true} = M\,\Sigma_{\bar v}\,M$.
The wrench noise is $J_W^{-T}\Sigma_{dd}J_W^{-1}$ for the DKF and $\Sigma_{FF}$ for the wrench filter.
The filter's own $R$ and $S_p$ set $K_\infty$; the true noise sets $\Sigma$: a filter whose bandwidths are high along the joint directions where the true noise is large passes more of it, even at the same average bandwidth.
