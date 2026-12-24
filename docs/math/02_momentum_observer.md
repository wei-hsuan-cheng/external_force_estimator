# 2. Momentum Observer

The generalized momentum observer [1, 2] estimates the external joint torque as a first-order low-pass of it, from the [momentum model](01_momentum_model.md).
Implementation: [momentum_observer.cpp](../../src/momentum_observer.cpp); usage: [momentum_observer.md](../momentum_observer.md).

![Block diagram of the momentum observer](../figures/momentum_observer.svg)

The residual $r$ is the momentum that the integral of the known input and of $r$ itself does not explain, times $K_O$.


## Residual

With the diagonal gain $K_O = \mathrm{diag}(K_i)$ (`observerGains`, in 1/s), the residual is

$$
r(t) = K_O\left(p(t) - p(t_0) - \int_{t_0}^{t}\left(u(s) + r(s)\right)ds\right), \qquad r(t_0) = 0
$$

It follows

$$
\dot r = K_O\left(\tau_{ext} - r\right), \qquad \frac{r_i(s)}{\tau_{ext,i}(s)} = \frac{K_i}{s + K_i}
$$

<details>
<summary>Derivation</summary>

Differentiating the residual and using $\dot p = u + \tau_{ext}$:

$$
\dot r = K_O\left(\dot p - u - r\right) = K_O\left(\tau_{ext} - r\right)
$$

which is, joint by joint, the first-order low-pass $K_i/(s + K_i)$ of $\tau_{ext,i}$, starting from $r(t_0) = 0$.

</details>


## Response

Each joint's estimate is a first-order low-pass of bandwidth $K_i$:

- a step $\Delta\tau$ gives $r(t) = \left(1 - e^{-K_i t}\right)\Delta\tau$, with a 10–90 % rise time of $\ln 9/K_i \approx 2.2/K_i$ and no overshoot;
- a sinusoid of frequency $\omega$ passes with the gain $K_i/\sqrt{\omega^2 + K_i^2}$ and the phase $-\arctan(\omega/K_i)$;
- a ramp $\dot\tau_{ext} = a$ is followed with the lag error $a/K_i$.

With equal gains on every joint, the estimate is the same low-pass of every joint direction, so $r$ stays parallel to $\tau_{ext}$ during a transient, and so does the wrench that $r$ maps to.


## Discrete Update

Per update of period $h$, with $u_k$ from the $k$-th sample and the residual of the previous update in the integrand:

$$
\iota_k = \iota_{k-1} + \frac{h}{2}\left(u_k + r_{k-1} + u_{k-1} + r_{k-2}\right), \qquad r_k = K_O\left(p_k - \iota_k\right)
$$

started at $\iota_0 = p_0$ and $r_0 = 0$.
For a constant external torque, the error $e_k = \tau_{ext} - r_k$ of each joint follows

$$
e_k - \left(1 - \frac{K h}{2}\right)e_{k-1} + \frac{K h}{2}\,e_{k-2} = 0
$$

It is stable for $Kh < 2$, and rings for $Kh > 6 - 4\sqrt 2 \approx 0.34$, where the roots are complex.
At 1 kHz, $K = 100$ gives $Kh = 0.1$, two real roots near $e^{-Kh}$ and $Kh/2$; an update after a 16 ms gap ($Kh = 1.6$) rings.

<details>
<summary>Derivation</summary>

Integrating $\dot p = u + \tau_{ext}$ by the same trapezoidal rule, $p_k - p_{k-1} = \frac{h}{2}\left(u_k + u_{k-1}\right) + h\,\tau_{ext}$ for a constant $\tau_{ext}$.
Subtracting the update of $\iota$:

$$
r_k - r_{k-1} = K\left(p_k - p_{k-1} - \iota_k + \iota_{k-1}\right) = K h\left(\tau_{ext} - \frac{r_{k-1} + r_{k-2}}{2}\right)
$$

so $e_k = e_{k-1} - \frac{Kh}{2}\left(e_{k-1} + e_{k-2}\right)$.
Its characteristic polynomial $z^2 - (1 - x)\,z + x$ with $x = Kh/2$ has the root product $x$ and is stable (Jury) for $x < 1$.
The roots are complex for $(1 - x)^2 < 4x$, that is $x^2 - 6x + 1 < 0$, $x > 3 - 2\sqrt 2$.

</details>


## Noise

With the measured momentum $y = p + \nu$ and the computed input $u + n_u$ (torque noise and model error),

$$
r = \frac{K}{s + K}\left(\tau_{ext} - n_u\right) + \frac{K s}{s + K}\,\nu
$$

The momentum noise passes at the gain $K$ at high frequency: in the discrete update, $r_k$ contains $K\nu_k$ directly.
For white noises of variances $\sigma_\nu^2$ and $\sigma_u^2$ per sample, and $Kh \ll 1$, each joint's residual has the standard deviations

$$
\sigma_r \approx K\,\sigma_\nu \quad \text{(momentum noise)}, \qquad \sigma_r \approx \sigma_u\sqrt{\frac{K h}{2}} \quad \text{(input noise)}
$$

The momentum noise term grows linearly with the bandwidth, the input noise term with its square root.

<details>
<summary>Derivation</summary>

Replacing $p$ by $y = p + \nu$ and $u$ by $u + n_u$ in the residual and differentiating:

$$
\dot r = K\left(\dot p + \dot\nu - u - n_u - r\right) = K\left(\tau_{ext} - n_u + \dot\nu - r\right)
$$

which gives the transfer functions above.
A white noise of variance $\sigma^2$ per sample has the spectral density $\sigma^2 h$.
The input noise passes through $K/(s + K)$, whose noise bandwidth $\int_{-\infty}^{\infty}\lvert K/(j\omega + K)\rvert^2\,d\omega/2\pi$ is $K/2$, so $\sigma_r^2 = \sigma_u^2 h K/2$.
The momentum noise term tends to $K\nu$ at high frequency and its variance integral diverges in continuous time; in the discrete update, $r_k = K(y_k - \iota_k)$ with $\iota_k$ independent of $\nu_k$, so $\sigma_r \approx K\sigma_\nu$ for $Kh \ll 1$.

</details>


## Wrench by Damped Weighted Least Squares

If the only external force acts at the end effector, $\tau_{ext} = J^T W$ ([part 1](01_momentum_model.md#wrench-at-the-end-effector)).
The wrench ([wrench_projection.cpp](../../src/wrench_projection.cpp)) is

$$
\hat W = \arg\min_W \left\lVert J^T W - r\right\rVert^2_{\Sigma_\tau^{-1}} + \lambda^2\lVert W\rVert^2 = \left(J\Sigma_\tau^{-1}J^T + \lambda^2 I_6\right)^{-1}J\,\Sigma_\tau^{-1}\,r
$$

with $\Sigma_\tau = \mathrm{diag}(\sigma_{\tau,i}^2)$ the torque variance of each joint (`jointTorqueStdDev`) and the damping $\lambda$: `dampingMin`, or `dampingHigh` when the smallest singular value of $J$ is below `sigmaMinThreshold`.
For a square, well-conditioned $J$ and a small $\lambda$, $\hat W \approx J^{-T} r$, whatever $\Sigma_\tau$.
The damping biases the wrench toward zero by about $\lambda^2\left(J\Sigma_\tau^{-1}J^T\right)^{-1}\hat W$, most along the directions of small singular values of $J$.

<details>
<summary>Derivation</summary>

The cost is $(J^T W - r)^T\Sigma_\tau^{-1}(J^T W - r) + \lambda^2 W^T W$.
Its gradient in $W$, $2J\Sigma_\tau^{-1}(J^T W - r) + 2\lambda^2 W$, is zero at

$$
\left(J\Sigma_\tau^{-1}J^T + \lambda^2 I_6\right)\hat W = J\Sigma_\tau^{-1}r
$$

For an invertible $J$ and $\lambda = 0$, $\hat W = J^{-T}\Sigma_\tau J^{-1}J\Sigma_\tau^{-1}r = J^{-T}r$.
With $\lambda > 0$, $\hat W_\lambda = (A + \lambda^2 I)^{-1}A\,\hat W_0$ with $A = J\Sigma_\tau^{-1}J^T$, so $\hat W_\lambda - \hat W_0 = -\lambda^2 (A + \lambda^2 I)^{-1}\hat W_0$.

</details>

The estimate is valid when $r$ is finite, $J$ is not singular, and the wrench explains the residual:

$$
\frac{\left\lVert r - J^T\hat W\right\rVert}{\lVert r\rVert} \le \texttt{relativeProjectionErrorThreshold}
$$

On a 6-joint arm, $J^T\hat W \approx r$ for any $r$, so this test only rejects singular configurations; on a redundant arm it flags a contact away from the end effector.


## References

1. A. De Luca and R. Mattone, "Sensorless robot collision detection and hybrid force/motion control," in *Proc. IEEE International Conference on Robotics and Automation (ICRA)*, 2005.
2. S. Haddadin, A. De Luca and A. Albu-Schäffer, "Robot collisions: A survey on detection, isolation, and identification," *IEEE Transactions on Robotics*, vol. 33, no. 6, pp. 1292–1312, 2017.
