# 4. Momentum Wrench Kalman Filter

The momentum wrench Kalman filter [1, 2] estimates the end-effector wrench directly, as the random-walk state of the filter of [part 3](03_momentum_dkf.md) with $G = J_W^T$.
Implementation: [momentum_wrench_kf_estimator.cpp](../../src/momentum_wrench_kf_estimator.cpp) and [momentum_kalman_filter.cpp](../../src/momentum_kalman_filter.cpp); usage: [momentum_wrench_kf.md](../momentum_wrench_kf.md).

![Block diagram of the momentum wrench Kalman filter](../figures/momentum_wrench_kf.svg)

The filter of [part 3](03_momentum_dkf.md) with the wrench as the disturbance state, fed back through $J_W(q)^T$, drawn as its continuous-time equivalent.


## Model

If the only external force is a wrench $F = [f; m]$ at the end-effector origin, in world-aligned axes, then $\tau_{ext} = J_W(q)^T F$ ([part 1](01_momentum_model.md#wrench-at-the-end-effector)) and

$$
\dot p = u + J_W(q)^T F + w_p, \qquad \dot F = w_F, \qquad y = p + \nu
$$

with the state $z = [p; F]$ of $n + 6$ entries and the random walk of spectral density

$$
S_F = \begin{bmatrix} s_f I_3 & 0 \\ 0 & s_\tau I_3 \end{bmatrix}
$$

(`forceProcessNoise`, `torqueProcessNoise`), the same in any rotated axes.
In world-aligned axes, a contact fixed in the world is a constant state while the arm moves; in the end-effector axes it would turn with the tool.


## Discretization and Recursion

The filter is the one of [part 3](03_momentum_dkf.md#exact-discretization) with

$$
G = \frac{1}{2}\left(J_W(q_{k-1})^T + J_W(q_k)^T\right)
$$

the average over the two samples of the update, the same measurement covariance $R$, recursion and normalized innovation squared.
It is a linear time-varying Kalman filter under a frozen Jacobian over each period.
At activation $\hat F = 0$, with the standard deviations `initialForceStdDev` and `initialTorqueStdDev`.


## Outputs

The wrench and its covariance are reported in the end-effector axes, as every estimator reports them, with $T = \mathrm{blkdiag}(R_e^T, R_e^T)$:

$$
\hat W = T\hat F, \qquad P_W = T\,P_{FF}\,T^T, \qquad \sigma_W = \sqrt{\mathrm{diag}\,P_W}
$$

The external joint torque is the one the wrench explains, with its standard deviation:

$$
\hat\tau_{ext} = J^T\hat W = J_W^T\hat F, \qquad \sigma_{\tau_{ext}} = \sqrt{\mathrm{diag}\left(J^TP_WJ\right)}
$$

The estimate is valid when it is finite and the smallest singular value of $J$ is at least `sigmaMinThreshold`.
Near a singular configuration, some wrench directions barely move the joints: the filter keeps their estimate close to the prior, and their standard deviation grows.


## External Joint Torque Beyond the Wrench

The filter's external torque is $J_W^T\hat F$: it holds only what a wrench at the end effector can explain.
A joint-space term $\tau_r$ next to the wrench, $\tau_{ext} = J_W^T F + \tau_r$, cannot be estimated as a second state, because the momentum sees only the sum:

$$
\begin{bmatrix} J_W^T & I_n \end{bmatrix}\begin{bmatrix} F \\ \tau_r \end{bmatrix} = 0 \quad \text{for} \quad \tau_r = -J_W^T F
$$

so $(F + \delta F,\ \tau_r - J_W^T\delta F)$ fits the momentum as well as $(F, \tau_r)$ for any $\delta F$, on any number of joints; the filter would split the torque by its priors on $F$ and $\tau_r$ alone.
Splitting it needs an assumption on $\tau_r$.
On a redundant arm ($n > 6$), $\tau_r$ restricted to the complement of the range of $J_W^T$ is observable, and it shows a contact away from the end effector; that is the residual $\hat d - J^T\hat W$ of the DKF's projection ([part 3](03_momentum_dkf.md#wrench-and-uncertainty)).
On a 6-joint arm, the range of $J_W^T$ is the whole joint space and no estimator can tell the contact location from the joint torques ([part 1](01_momentum_model.md#wrench-at-the-end-effector)): the DKF's $\hat d$ and the wrench filter's $J_W^T\hat F$ are both the full external torque, filtered differently.


## Equivalence with the DKF

At a fixed configuration, with a square, invertible $J_W$ and the same $S_p$ and $R$, the wrench filter is the DKF with

$$
S_d = J_W^T S_F J_W \qquad \Longleftrightarrow \qquad S_F = J_W^{-T} S_d J_W^{-1}
$$

and in particular the DKF of $S_d = s_d I$ for $S_F = s_d\left(J_WJ_W^T\right)^{-1}$.
Both estimate the same joint torque; the wrench filter maps it to the wrench exactly instead of by damped least squares.
A diagonal $S_F$ matches the DKF only on average: its joint-space prior $J_W^T S_F J_W$ is not isotropic.

<details>
<summary>Derivation</summary>

With $d = J_W^T F$ at a fixed $J_W$, $\dot d = J_W^T w_F$, a random walk of density $J_W^T S_F J_W$, and the momentum model is the DKF's with $G = I$.
The map $F \mapsto d$ is invertible, so the two filters' estimates and covariances map into each other: $\hat d = J_W^T\hat F$ and $P_{dd} = J_W^T P_{FF} J_W$.

</details>


## Bandwidth per Joint Direction

By the equivalence and [part 3](03_momentum_dkf.md#anisotropic-noise-models), with $S_p = 0$ the steady filter at a fixed configuration splits along the eigenvectors $v_i$ of $R^{-1/2}J_W^T S_F J_W R^{-1/2}$, each a Butterworth low-pass with

$$
\omega_i = \left(\frac{\lambda_i\left(R^{-1/2}J_W^T S_F J_W R^{-1/2}\right)}{h}\right)^{1/4}
$$

For $S_F = sI_6$ and $R = rI_n$ these are the singular directions of $J$, with $\omega_i = \left(\sigma_i^2 s/(r h)\right)^{1/4}$ for the singular value $\sigma_i$: a wrench direction with a long lever is estimated faster than one with a short lever.
On the UR5 at its home pose, the $S_F$ that the benchmark matches to 100 rad/s (1.25 N²/s, 0.13 (N m)²/s, $\sigma_p = 10^{-3}$ N m s) gives $\omega_i$ from 83 to 186 rad/s.


## Cross-Axis Transients

When the $\omega_i$ differ, a wrench step along one axis leaks into the other axes while it settles.
For a step $F_0$ at a fixed configuration, with the step responses $s_i(t)$ of the Butterworth filters ($s_i \to 1$),

$$
\hat F(t) - F_0 = \sum_i c_i\left(s_i(t) - 1\right)J_W^{-T}R^{1/2}v_i, \qquad c_i = v_i^TR^{-1/2}J_W^TF_0
$$

If every $\omega_i$ is the same, this is $(s(t) - 1)\,F_0$, along $F_0$: the transient stays on the axis of the step, as for the DKF of isotropic $S_d$ and the momentum observer of equal gains.
Otherwise the components settle at different speeds, and the error has components off $F_0$ until all $s_i$ reach 1.
Lowering one of $s_f$, $s_\tau$ far below the other spreads the $\omega_i$ further; a full $S_F = s_d\left(J_WJ_W^T\right)^{-1}$ of one configuration removes the transients there, and the step model of [part 6](06_multiple_model.md#step-model-prior) at every configuration.

<details>
<summary>Derivation</summary>

In the coordinates $d' = R^{-1/2}d$ of [part 3](03_momentum_dkf.md#anisotropic-noise-models), the step is $d_0' = R^{-1/2}J_W^TF_0 = \sum_i c_iv_i$, and each coordinate along $v_i$ is estimated by its own filter, $\hat d'(t) = \sum_i c_i s_i(t)\,v_i$.
Back to the wrench, $\hat F = J_W^{-T}R^{1/2}\hat d'$ and $F_0 = J_W^{-T}R^{1/2}\sum_i c_iv_i$.

</details>


## A Wrench Fixed in the World

While the arm moves under a constant world wrench $F_0$, the joint torque $J_W(q)^TF_0$ changes, and an estimator of the joint torque lags it: the DKF by $\sqrt 2\,\dot d/\omega_n$ and the momentum observer by $\dot d/K$ for a ramp ([part 3](03_momentum_dkf.md#steady-state-a-butterworth-low-pass), [part 2](02_momentum_observer.md#response)), with

$$
\dot d = \dot J_W(q,\dot q)^T F_0
$$

The wrench filter's state $F_0$ does not change, so it has no such lag; only the model error and the Jacobian averaged over the period remain.


## References

1. A. Wahrburg, E. Morara, G. Cesari, B. Matthias and H. Ding, "Cartesian contact force estimation for robotic manipulators using Kalman filters and the generalized momentum," in *Proc. IEEE International Conference on Automation Science and Engineering (CASE)*, 2015.
2. A. Wahrburg, J. Bös, K. D. Listmann, F. Dai, B. Matthias and H. Ding, "Motor-current-based estimation of Cartesian contact forces and torques for robotic manipulators and its application to force control," *IEEE Transactions on Automation Science and Engineering*, vol. 15, no. 2, pp. 879–886, 2018.
