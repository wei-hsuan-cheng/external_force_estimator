# Math of the Estimators

The derivations behind the estimators of this package, from the shared momentum model to the filters and their comparison.
The estimator pages in [docs/](..) describe the controllers and their parameters; these pages derive what they compute.
Derivations are folded under "Derivation"; the results above them stand on their own.


## Reading Guide

| Part | Content | Read for |
| --- | --- | --- |
| [1. Momentum model](01_momentum_model.md) | Arm dynamics with reflected inertia and friction, the generalized momentum, model errors, the velocity filter, the wrench at the end effector | every estimator |
| [2. Momentum observer](02_momentum_observer.md) | The residual, its first-order response, the discrete update and its stability, noise, the wrench by damped least squares | `MomentumObserverController` |
| [3. Momentum DKF](03_momentum_dkf.md) | The state-space model, exact discretization, the Kalman filter, its Butterworth steady state, process noise, noise, anisotropic noise models | `MomentumDkfController` |
| [4. Momentum wrench KF](04_momentum_wrench_kf.md) | The wrench as the state, outputs, what it can say about the joint torque, the equivalence with the DKF, bandwidth per joint direction, cross-axis transients, a wrench fixed in the world | `MomentumWrenchKfController` |
| [5. Comparison](05_comparison.md) | Responses side by side, matched tunings, noise, the noise analysis at a fixed configuration | choosing and tuning an estimator |
| [6. Multiple-model wrench KF](06_multiple_model.md) | A hold, a step and a ramp model, the isotropic step and ramp priors, the interacting multiple model recursion, mixing models of unequal dimension, model transitions, switching, scoring the transients, evidence | `multipleModel` of `MomentumWrenchKfController` |

Part 1 first; parts 2 to 4 each build on it, part 4 on part 3, and part 6 on part 4.


## Notation

| Symbol | Meaning | Unit |
| --- | --- | --- |
| $n$ | number of joints | |
| $q,\ \dot q,\ \ddot q$ | joint positions, velocities, accelerations | rad, rad/s, rad/s² |
| $\bar v$ | low-pass filtered joint velocity | rad/s |
| $M(q)$ | joint-space mass matrix, reflected rotor inertia $B$ included | kg m² |
| $C(q,\dot q)$, $g(q)$ | Coriolis matrix (Christoffel symbols), gravity torque | N m s, N m |
| $\tau_m$, $\tau_f$ | motor torque (effort minus bias), friction torque | N m |
| $\tau_{ext}$, $d$ | external joint torque; $d$ as a filter state | N m |
| $p$ | generalized momentum $M\dot q$ | N m s |
| $\beta$, $u$ | $g - C^T\dot q + \tau_f$; the known input $\tau_m - \beta$ | N m |
| $J$, $J_W$ | end-effector Jacobian in its own axes (`LOCAL`), in world-aligned axes (`LOCAL_WORLD_ALIGNED`) | |
| $R_e$ | end-effector orientation in the world | |
| $W$, $F$ | wrench $[f; m]$ at the end effector, in its axes and in world-aligned axes | N, N m |
| $h$ | update period | s |
| $K_O = \mathrm{diag}(K_i)$ | observer gains, the observer's bandwidth | 1/s |
| $S_p$, $S_d$, $S_F$ | spectral densities of the momentum, disturbance and wrench random walks | (N m)² s, (N m)²/s, N²/s and (N m)²/s |
| $\sigma_p$, $\sigma_v$, $R$ | momentum and velocity noise, momentum measurement covariance | N m s, rad/s, (N m s)² |
| $\omega_n$, $\omega_i$ | bandwidth of a Kalman filter, of one joint direction | rad/s |
| $\Sigma_\tau$, $\lambda$ | torque weights and damping of the wrench projection | (N m)² |
| $\omega_s$, $\delta$ | bandwidth of the step model, damping of its wrench prior | rad/s |
| $\dot F$, $\omega_r$ | wrench rate of the ramp model, bandwidth of the ramp model | N/s, rad/s |
| $\mu_j$, $\tau_j$, $\pi_{ij}$ | probability and mean duration of model $j$, transition probability from model $i$ to $j$ | s for $\tau_j$ |

Vectors of joint quantities follow the joint order of the Pinocchio model; a spectral density $S$ makes a white noise of covariance $Sh$ over a period $h$.
