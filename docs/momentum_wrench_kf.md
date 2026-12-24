# Momentum Wrench Kalman Filter

`MomentumWrenchKfController` estimates the end-effector wrench of a fixed-base arm directly, as the state of a linear Kalman filter on the generalized momentum [1, 2], with its uncertainty.
It uses the model and inputs of the [momentum observer](momentum_observer.md) and the filter of the [momentum DKF](momentum_dkf.md), with the wrench in place of the external joint torque.
The implementation is [momentum_wrench_kf_estimator.cpp](../src/momentum_wrench_kf_estimator.cpp); the derivations are in [math/](math/README.md), parts [4](math/04_momentum_wrench_kf.md) and [6](math/06_multiple_model.md).

![Block diagram of the momentum wrench Kalman filter](figures/momentum_wrench_kf.svg)

The inputs $y$, $u$ and $J_W$ come from the joint states ([block diagram](math/01_momentum_model.md)); the filter is drawn as its continuous-time equivalent.


## Model

If the only external force acts at the end effector, the momentum $p = M(q)\dot q$ follows

$$
\dot p = u + J_W(q)^T F + w_p, \qquad \dot F = w_F, \qquad y = p + \nu
$$

with $u = \tau_m - \beta(q,\dot q)$ as in the momentum observer, and the wrench $F = [f; m]$ at the end-effector origin in world-aligned axes (Pinocchio `LOCAL_WORLD_ALIGNED`, $J_W = \mathrm{blkdiag}(R, R)\,J$ with $R$ the end-effector orientation).
In these axes, a contact fixed in the world is a constant state while the arm moves; in the end-effector axes it would turn with the tool.
The random walk has the spectral density $S_F = \mathrm{diag}(S_f I_3, S_\tau I_3)$ (`forceProcessNoise`, `torqueProcessNoise`), the same in any axes.

The state is $z = [p; F]$, $n + 6$ entries.
The filter is the DKF's ([momentum_kalman_filter.cpp](../src/momentum_kalman_filter.cpp)) with $G = J_W^T$, evaluated at the measured $q$ and averaged over the two samples of a step: a linear time-varying Kalman filter under a frozen Jacobian, with the same discretization, measurement covariance $R$, update and normalized innovation squared.
At activation $\hat F = 0$, with the standard deviations `initialForceStdDev` and `initialTorqueStdDev`.


## Outputs

The wrench and its covariance are rotated into the end-effector axes, as every estimator reports them:

$$
\hat W = \mathrm{blkdiag}(R^T, R^T)\,\hat F, \qquad \sigma_W = \sqrt{\mathrm{diag}\left(\mathrm{blkdiag}(R^T, R^T)\,P_{FF}\,\mathrm{blkdiag}(R, R)\right)}
$$

The external joint torque is the one the wrench explains, $J^T\hat W$, with the standard deviation $\sqrt{\mathrm{diag}(J^T P_W J)}$; the projection errors are zero.

The estimate is valid when it is finite and the smallest singular value of $J$ is at least `sigmaMinThreshold`.
Near a singular configuration, some wrench directions barely move the joints: the filter keeps their estimate close to the prior, and their standard deviation grows.


## Bandwidth

With $S_p = 0$ at a fixed configuration, the filter is the DKF with $S_d$ when $J^T S_F J = S_d I$, that is $S_F = S_d (JJ^T)^{-1}$ for a square $J$: both estimate the same joint torque, and the wrench filter maps it to the wrench exactly.
For $S_F = S I_6$ and $R = r I_n$, each singular direction of $J$, of singular value $\sigma$, is a second-order Butterworth low-pass with

$$
\omega_n = \left(\frac{\sigma^2 S}{r\,h}\right)^{1/4}
$$

so a wrench direction with a long lever is estimated faster than one with a short lever.
To match a DKF of $S_d$ near a working configuration, average $S_d\,(JJ^T)^{-1}$ there over the force and the torque axes; the [UR5 benchmark](../benchmark/README.md) does so at the home pose.


## Compared with the DKF

- A world-fixed wrench: the DKF's joint torque $J_W^T F$ changes as the arm moves and its estimate lags it; the wrench filter's state does not change.
- One wrench at one frame: the wrench filter has no projection residual, so it cannot flag a contact away from the end effector, which biases the wrench; on a 6-joint arm $J$ is square and no estimator can tell from the joint torques alone. The DKF's external joint torque does not assume the contact location.
- Size: $n + 6$ states against $2n$, the same for a 6-joint arm.
- Tuning: a diagonal $S_F$ is not isotropic in joint space, so the bandwidth differs between joint directions; on the UR5 this gives transients on the other axes at a wrench step and more noise than the DKF at the same rise time, and tuned for the lowest RMSE, a slow torque estimate whose steps the force estimate takes at first; the [multiple model](#multiple-model) removes these transients ([benchmark](../benchmark/README.md#steps)).


## Multiple Model

With `multipleModel.enabled`, the filter runs as an interacting multiple model [3] of two wrench filters: a hold model, the random walk above, and a step model of spectral density

$$
S_F^{step} = \omega_s^4\,h\left(J_W R^{-1} J_W^T + \delta I_6\right)^{-1}
$$

with $\omega_s$ `stepBandwidth` and a small $\delta$ set by `sigmaMinThreshold`: the momentum noise mapped to the wrench, the same bandwidth $\omega_s$ along every joint direction, and no transient on the other axes at a step ([math](math/06_multiple_model.md#step-model-prior)).
Each update, the filters start from a mix of both estimates, update on the momentum, and are weighed by the likelihood of their innovations; the output is the probability-weighted sum of the two.

![Block diagram of the multiple-model wrench filter](figures/multiple_model.svg)

A constant wrench is estimated by the quiet hold model, and a change by the step model until it has settled.
The hold model must be slower than the step model along every joint direction: with `forceProcessNoise` and `torqueProcessNoise` low, and `stepBandwidth` above their bandwidths.
The probability of the step model is exported as `diagnostics.step_probability`.

With `multipleModel.rampModel` as well, a third, ramp model also estimates the wrench rate $\dot F$, driven by a white $\ddot F$ of density

$$
S_{\dot F}^{ramp} = \omega_r^6\,h\left(J_W R^{-1} J_W^T + \delta I_6\right)^{-1}
$$

with $\omega_r$ `rampBandwidth`: a third-order Butterworth low-pass of bandwidth $\omega_r$ along every joint direction, with no error on a ramp, where the hold model lags it ([math](math/06_multiple_model.md#ramp-model)).
It follows ramps and slow sinusoids, which the hold model lags and the step model catches up with in bursts.
The hold and step models then hold the rate at zero, and the mixing gives the ramp filter its own rate in their place ([math](math/06_multiple_model.md#mixing-with-the-ramp-model)).
The probability of the ramp model is exported as `diagnostics.ramp_probability`.
On the UR5 benchmark it lowers the error on a 0.5 Hz force from 1.82 to 1.05 N, but also takes the error torques of the model in fast motion for a wrench, up to 1.7 N on the axes without a force against 0.7 N without it: it suits slowly changing forces on a well identified model ([benchmark](../benchmark/README.md#model-errors)).


## Configuration

The parameters are those of the momentum DKF without the disturbance and projection parameters (`disturbanceProcessNoise`, `initialDisturbanceStdDev`, `jointTorqueStdDev`, `dampingMin`, `dampingHigh`, `relativeProjectionErrorThreshold`), plus:

| Parameter | Meaning | Default |
| --- | --- | --- |
| `forceProcessNoise` | $S_f$ of each world-axis force [N² / s] | 1e-3 (about 20 rad/s for a 0.4 m lever) |
| `torqueProcessNoise` | $S_\tau$ of each world-axis torque [(N m)² / s] | 1.6e-4 |
| `initialForceStdDev` | standard deviation of each force at activation [N] | 10 |
| `initialTorqueStdDev` | standard deviation of each torque at activation [N m] | 1 |
| `sigmaMinThreshold` | smallest singular value of $J$ of a valid estimate | 0.03 |
| `multipleModel.enabled` | run the hold and step models as an interacting multiple model | false |
| `multipleModel.stepBandwidth` | $\omega_s$ of the step model [rad/s] | 100 |
| `multipleModel.stepMeanDuration` | mean time the step model stays active [s] | 0.05 |
| `multipleModel.holdMeanDuration` | mean time between wrench changes [s] | 1 |
| `multipleModel.rampModel` | add the ramp model to the hold and step models | false |
| `multipleModel.rampBandwidth` | $\omega_r$ of the ramp model [rad/s] | 30 |
| `multipleModel.rampMeanDuration` | mean time the ramp model stays active [s] | 0.5 |

The schema is [config/momentum_wrench_kf_parameter.yaml](../config/momentum_wrench_kf_parameter.yaml).
The controller exports the interfaces of the DKF, standard deviations, normalized innovation squared, and step and ramp probabilities included.


## References

1. A. Wahrburg, E. Morara, G. Cesari, B. Matthias and H. Ding, "Cartesian contact force estimation for robotic manipulators using Kalman filters and the generalized momentum," in *Proc. IEEE International Conference on Automation Science and Engineering (CASE)*, 2015.
2. A. Wahrburg, J. Bös, K. D. Listmann, F. Dai, B. Matthias and H. Ding, "Motor-current-based estimation of Cartesian contact forces and torques for robotic manipulators and its application to force control," *IEEE Transactions on Automation Science and Engineering*, vol. 15, no. 2, pp. 879–886, 2018.
3. H. A. P. Blom and Y. Bar-Shalom, "The interacting multiple model algorithm for systems with Markovian switching coefficients," *IEEE Transactions on Automatic Control*, vol. 33, no. 8, pp. 780–783, 1988.
