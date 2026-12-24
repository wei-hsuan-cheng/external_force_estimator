# Momentum Observer

`MomentumObserverController` estimates the external joint torque of a fixed-base arm with a generalized momentum observer [1, 2], and the end-effector wrench that explains it by damped weighted least squares.
It needs the joint positions, velocities and motor torques only, and no joint acceleration.
The implementation is [momentum_observer.cpp](../src/momentum_observer.cpp); the derivations are in [math/](math/README.md), parts [1](math/01_momentum_model.md) and [2](math/02_momentum_observer.md).

![Block diagram of the momentum observer](figures/momentum_observer.svg)

The inputs $y$ and $u$ come from the joint states ([block diagram](math/01_momentum_model.md)).


## Model

The arm's dynamics, with the external torque $\tau_{ext}$:

$$
M(q)\ddot q + C(q,\dot q)\dot q + g(q) = \tau_m - \tau_f(q,\dot q) + \tau_{ext}
$$

$M$ includes the reflected inertia of each joint on its diagonal (`armature`, Pinocchio's `model.armature`).
$\tau_m$ is the motor torque, the effort state, minus `torqueBias`.
$\tau_f$ is the torque that overcomes the joint friction ([joint_friction.hpp](../include/external_force_estimator/joint_friction.hpp)):

$$
\tau_{f,i} = (f_{c,i} + k_{c,i}\,|g_i(q)|)\tanh(\dot q_i/\epsilon) + f_{v,i}\,\dot q_i + a_{s,i}\,e^{-(\dot q_i/v_{s,i})^2}\tanh(\dot q_i/\epsilon)
$$

Every friction coefficient defaults to zero.


## Observer

With the generalized momentum $p = M(q)\dot q$ and $\dot M = C + C^T$, the dynamics read

$$
\dot p = \tau_m - \beta(q,\dot q) + \tau_{ext}, \qquad \beta = g(q) - C(q,\dot q)^T\dot q + \tau_f(q,\dot q)
$$

The observer residual

$$
r(t) = K_O\left(p(t) - p(t_0) - \int_{t_0}^{t}\left(\tau_m - \beta + r\right)ds\right)
$$

follows $\dot r = K_O(\tau_{ext} - r)$: each joint's estimate is a first-order low-pass of its external torque, with the bandwidth $K_{O,i}$ (`observerGains`, in 1/s).
At a reset, the integral starts at $p(t_0)$, so $r(t_0) = 0$.

Per update of period $\Delta t$:

1. Low-pass the joint velocity, $\bar v \leftarrow \bar v + \alpha(\dot q - \bar v)$ with $\alpha = 1 - e^{-2\pi f_c\Delta t}$ (`velocityFilterCutoffHz`); $p$, $C$ and $\tau_f$ use $\bar v$.
2. $M$ from CRBA, $g$, $C$ and the end-effector Jacobian $J$ from Pinocchio, at the measured $q$.
3. Integrate $\tau_m - \beta + r$ with the trapezoidal rule, then $r = K_O(p - \text{integral})$.

The residual uses the previous update's $r$ in the integrand.


## Wrench

If the only external force acts at the end effector, $\tau_{ext} = J(q)^T W$, with $W = [f; m]$ at the frame's origin in its axes (Pinocchio `LOCAL`).
The wrench is the damped weighted least-squares solution

$$
\hat W = \left(J R^{-1} J^T + \lambda^2 I_6\right)^{-1} J R^{-1} r, \qquad R = \mathrm{diag}(\sigma_i^2)
$$

with $\sigma_i$ the torque standard deviation of joint $i$ (`jointTorqueStdDev`).
The damping $\lambda$ is `dampingMin`, or `dampingHigh` when the smallest singular value of $J$ is below `sigmaMinThreshold`.

The estimate is valid when $r$ is finite, $J$ is not singular, and the wrench explains the residual:

$$
\frac{\lVert r - J^T\hat W\rVert}{\lVert r\rVert} \le \texttt{relativeProjectionErrorThreshold}
$$

A contact away from the end effector, on the forearm for example, leaves a large part of $r$ unexplained, and the estimate is invalid; $r$ itself is still the external joint torque.


## References

1. A. De Luca and R. Mattone, "Sensorless robot collision detection and hybrid force/motion control," in *Proc. IEEE International Conference on Robotics and Automation (ICRA)*, 2005.
2. S. Haddadin, A. De Luca and A. Albu-Schäffer, "Robot collisions: A survey on detection, isolation, and identification," *IEEE Transactions on Robotics*, vol. 33, no. 6, pp. 1292–1312, 2017.
