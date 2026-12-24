# 1. Momentum Model

Every estimator of this package observes the same equation: the generalized momentum of the arm changes by the known torques and by the external torque.
This part derives it, and how the joint torque relates to a wrench at the end effector.
Notation is in the [reading guide](README.md#notation).

![Block diagram: the measured momentum, the known input and the Jacobian](../figures/momentum_model.svg)

From the joint states, every estimator gets the measured momentum $y$, the known input $u$ and the Jacobian $J_W$; the estimators differ only in the block on the right.


## Arm Dynamics

A fixed-base arm of $n$ joints, with the reflected rotor inertia of each joint and joint friction, follows

$$
M(q)\,\ddot q + C(q,\dot q)\,\dot q + g(q) = \tau_m - \tau_f(q,\dot q) + \tau_{ext}
$$

with $M = M_{rb}(q) + B$ the rigid-body mass matrix plus $B = \mathrm{diag}(b_i)$, the reflected rotor inertia of each joint on the joint side (`armature`, Pinocchio's `model.armature`).
$B$ is constant, so $\dot M = \dot M_{rb}$; the gyroscopic coupling of the rotors is neglected, as in Pinocchio.
$C$ is the Coriolis matrix of the Christoffel symbols of $M$ (Pinocchio `computeCoriolisMatrix`), $g$ the gravity torque, $\tau_m$ the motor torque (the effort state minus `torqueBias`), and $\tau_{ext}$ the external joint torque.

The friction torque ([joint_friction.hpp](../../include/external_force_estimator/joint_friction.hpp)) of joint $i$ is

$$
\tau_{f,i} = \left(f_{c,i} + k_{c,i}\,\lvert g_i(q)\rvert\right)\tanh\!\left(\frac{\dot q_i}{\epsilon}\right) + f_{v,i}\,\dot q_i + a_{s,i}\,e^{-(\dot q_i/v_{s,i})^2}\tanh\!\left(\frac{\dot q_i}{\epsilon}\right)
$$

Coulomb friction $f_c$, load-dependent Coulomb friction $k_c$, viscous friction $f_v$ and the Stribeck excess $a_s$ over the speed $v_s$.
The smooth sign $\tanh(\dot q/\epsilon)$ reaches 76 % of its value at $\lvert\dot q\rvert = \epsilon$ and 99.5 % at $3\epsilon$ (`coulombEpsilon`).
It is zero at rest: static friction is not modeled, so a joint held by friction shows its static friction as an external torque.
$\epsilon$ is part of the friction model: an identification that fits $f_c$ with one $\epsilon$ should be used with the same $\epsilon$.


## Generalized Momentum

The generalized momentum is

$$
p = M(q)\,\dot q
$$

and, with $\dot M = C + C^T$,

$$
\dot p = \tau_m - \beta(q,\dot q) + \tau_{ext}, \qquad \beta = g(q) - C(q,\dot q)^T\dot q + \tau_f(q,\dot q)
$$

The momentum needs the joint velocity, not the acceleration: no estimator here differentiates the velocity.

<details>
<summary>Derivation</summary>

With the Christoffel symbols $\Gamma_{ijk} = \frac{1}{2}\left(\partial_k M_{ij} + \partial_j M_{ik} - \partial_i M_{jk}\right)$, where $\partial_k = \partial/\partial q_k$, the Coriolis matrix is $C_{ij} = \sum_k \Gamma_{ijk}\,\dot q_k$.
By the symmetry of $M$,

$$
C_{ij} + C_{ji} = \frac{1}{2}\sum_k \left(\partial_k M_{ij} + \partial_j M_{ik} - \partial_i M_{jk} + \partial_k M_{ji} + \partial_i M_{jk} - \partial_j M_{ik}\right)\dot q_k = \sum_k \partial_k M_{ij}\,\dot q_k = \dot M_{ij}
$$

so $\dot M = C + C^T$.
Then

$$
\dot p = \dot M\dot q + M\ddot q = (C + C^T)\,\dot q + \tau_m - \tau_f + \tau_{ext} - C\dot q - g = \tau_m - \left(g - C^T\dot q + \tau_f\right) + \tau_{ext}
$$

</details>


## Known Input and Disturbance

With the known input $u = \tau_m - \beta$, the momentum is an integrator driven by the external torque:

$$
\dot p = u + \tau_{ext}
$$

The estimators measure $y = M(q)\,\bar v$, with $\bar v$ the filtered joint velocity, compute $u$ from the measured state, and estimate $\tau_{ext}$, or a wrench that produces it, from how $y$ departs from the integral of $u$.

A model error is a disturbance as well.
With the model $\hat M$ and $\hat\beta$ in place of the true $M$ and $\beta$, the estimators see

$$
\tau_{ext}^{app} = \frac{d}{dt}\left(\hat M\dot q\right) - \left(\tau_m - \hat\beta\right) = \tau_{ext} + \frac{d}{dt}\left(\Delta M\,\dot q\right) + \Delta\beta, \qquad \Delta M = \hat M - M, \quad \Delta\beta = \hat\beta - \beta
$$

An armature error $\Delta B$ adds $\Delta B\,\ddot q$, largest during fast torque changes, and a friction error adds itself.
No estimator of this package can tell a model error from an external torque; they differ only in how they filter both.


## Velocity Filter

The momentum and $\beta$ use the joint velocity after a first-order low-pass ([momentum_dynamics.cpp](../../src/momentum_dynamics.cpp)):

$$
\bar v_k = \bar v_{k-1} + \alpha\left(\dot q_k - \bar v_{k-1}\right), \qquad \alpha = 1 - e^{-2\pi f_c h}
$$

with $f_c$ `velocityFilterCutoffHz` and $h$ the update period.
It cuts the velocity noise, whose variance drops by $\alpha/(2 - \alpha)$ for white noise, but delays the measured momentum by about $T_c = 1/(2\pi f_c)$ against the torque, which the estimators take without delay.
To first order in $T_c$, and for a slowly varying $M$, the filter adds

$$
\tau_{ext}^{app} \approx \tau_{ext} - T_c\,\frac{d}{dt}\left(M\ddot q\right)
$$

so a step of the motor torque $\Delta\tau_m$, which steps $M\ddot q$, adds a pulse of area $-T_c\,\Delta\tau_m$ to the apparent external torque, and every estimator shows a short transient.
A higher $f_c$ shortens these transients and passes more velocity noise.

<details>
<summary>Derivation</summary>

The continuous equivalent of the filter is $\bar V = \dot Q/(1 + T_c s)$, so $\bar v \approx \dot q - T_c\,\ddot q$ to first order in $T_c$.
For a slowly varying $M$, the measured momentum is then $y = M\bar v \approx p - T_c\,M\ddot q$, and its rate $\dot y \approx \dot p - T_c\,\frac{d}{dt}(M\ddot q)$.
An estimator that compares $\dot y$ with $u$ sees $\dot y - u = \tau_{ext} - T_c\,\frac{d}{dt}(M\ddot q)$.
By the dynamics, $M\ddot q = \tau_m - \tau_f + \tau_{ext} - C\dot q - g$, so a step of $\tau_m$ is a step of $M\ddot q$, and its derivative is a pulse of area $\Delta\tau_m$.

</details>


## Wrench at the End Effector

A wrench $W = [f; m]$ that acts at the origin of the end-effector frame, in its axes, does the power $W^T V$ on the frame's twist $V = J(q)\,\dot q$, with $J$ the frame Jacobian in the same axes (Pinocchio `LOCAL`).
The joint torque that does the same power is

$$
\tau_{ext} = J(q)^T\,W
$$

In world-aligned axes at the same origin (Pinocchio `LOCAL_WORLD_ALIGNED`), with $R_e$ the orientation of the frame in the world,

$$
F = \begin{bmatrix} R_e & 0 \\ 0 & R_e \end{bmatrix} W, \qquad J_W = \begin{bmatrix} R_e & 0 \\ 0 & R_e \end{bmatrix} J, \qquad \tau_{ext} = J_W^T F
$$

because the rotation is orthogonal: $J_W^T F = J^T \mathrm{blkdiag}(R_e^T R_e, R_e^T R_e)\,W = J^T W$.

Contacts elsewhere add their own terms, $\tau_{ext} = \sum_c J_c^T W_c$ with the Jacobian $J_c$ of each contact point.
On a 6-joint arm away from singular configurations, $J$ is square and invertible, so every joint torque is $J^T W$ for $W = J^{-T}\tau_{ext}$: from the joint torques alone, a contact on the forearm is indistinguishable from some wrench at the end effector.
On an arm of more than 6 joints, the part of $\tau_{ext}$ outside the range of $J^T$ cannot come from the end effector, and shows a contact elsewhere.
