# UR5 Benchmark

A comparison of the estimators on a simulated UR5 that pushes against nothing and is pushed by known wrenches: MuJoCo applies a wrench profile at the tool while the inverse-dynamics MPC of [dynamics_mpc_controller](https://github.com/wei-hsuan-cheng/dynamics_mpc_controller) moves the arm, and the estimators run as controllers next to the MPC.
Every estimator sees the same 1 kHz joint samples; the ground truth is the wrench MuJoCo applied.
Two benchmarks come out of the same runs: the **wrench** at the tool (6-D) and the **external joint torque** of the six joints (6-D).

The full tables are in [results/results.md](results/results.md), the numbers in [results/metrics.json](results/metrics.json).


## Setup

- Plant: the UR5 MuJoCo model of dynamics_mpc_controller, with armature 0.022 kg m², damping 0.18 N m s/rad and friction loss 0.055 N m on every joint, at a 0.2 ms step, controlled by the inverse-dynamics MPC at 1 kHz.
- Estimators ([ur5_estimators.yaml](ur5_estimators.yaml)): the model of the MPC, with its identified armature (0.003 to 0.040 kg m²) and friction (Coulomb 0.055 N m, viscous 0.18 to 0.20 N m s/rad), so they see the same model error against the plant as the MPC; all at 1 kHz.
- Multiple model: the wrench KF runs a second time as an interacting multiple model of a quiet hold model and a step model of the same bandwidth along every joint direction (IMM), and a third time with a ramp model as well, which also estimates the wrench rate (IMM + ramp; `multipleModel`, [docs/math/06_multiple_model.md](../docs/math/06_multiple_model.md)).
- Tuning: each estimator is tuned for the lowest wrench error and off-axis peak under the assumed sensor noise, by [tune_ur5_estimators.py](tune_ur5_estimators.py) (below).
- Matched tuning, for the bandwidth sweep and as the tuner's start: the same bandwidth, 100 rad/s (16 Hz), for the momentum observer by `observerGains`, the DKF by $S_d = \omega_n^4 \sigma_p^2 h$ = 0.1 with $\sigma_p$ = 1e-3, $S_p$ = 0 ([docs/math/03_momentum_dkf.md](../docs/math/03_momentum_dkf.md)), and the wrench KF by the DKF's prior mapped to the wrench at the home pose, $S_d (JJ^T)^{-1}$ averaged over the force (1.25 N²/s) and the torque axes (0.13 (N m)²/s) ([docs/math/04_momentum_wrench_kf.md](../docs/math/04_momentum_wrench_kf.md)), all with a 100 Hz velocity filter.
- Wrench: applied at the `ur_arm_tool0` body, in world axes; compared in world axes.
- External joint torque: the truth is $J(q)^T W$ of the applied wrench, with $J$ the tool0 Jacobian in world axes at the recorded joint positions. The observer and the DKF estimate the joint torque; the wrench filters report $J^T \hat W$, the torque their wrench explains.


## Scenarios

[scenarios.py](scenarios.py) defines each scenario as a joint motion and a wrench profile, both functions of time from the scenario start.
The joint motions are sinusoids about the home pose, a different phase per joint, from 2 s on with a 1 s fade-in:

| Motion | Amplitude, frequency | Joint speed |
| --- | --- | --- |
| hold | the home pose | 0 |
| slow | 0.25 rad, 0.15 Hz | up to 0.24 rad/s |
| fast | 0.4 rad, 0.5 Hz | up to 1.26 rad/s |
| reversal | 0.05 rad, 0.5 Hz: a reversal every second, at low speed | up to 0.16 rad/s |

| Wrench | Profile (world axes) |
| --- | --- |
| steps | +20 N x, −15 N y, −20 N z, then +2 N m about z, 2 s each, from 4 s |
| ramp | 0 to 25 N along (0.6, −0.48, −0.64) in 3 s, 2 s hold, back to 0 in 3 s |
| sines | 10 N along x at 0.5, 2, 5 and 10 Hz |
| pulses | 30 N along x for 50, 50, 30 and 100 ms: impacts |
| arbitrary | a seeded, non-smooth wrench on all six axes from 2 to 22 s: jumps, kinks, a square wave, a sawtooth burst, a chirp and held noise, up to about 25 N and 2.5 N m |
| none | no contact |

| Scenario | Motion | Wrench | Measures |
| --- | --- | --- | --- |
| hold_steps | hold | steps | rise time, overshoot, steady-state error, bias and noise at rest |
| hold_ramp | hold | ramp | tracking of a slow change |
| hold_sines | hold | sines | amplitude ratio and phase |
| hold_pulses | hold | pulses | detection delay at 5 N, peak |
| slow_free, fast_free, reversal_free | slow, fast, reversal | none | the force read in free motion |
| slow_steps | slow | steps | steps while moving, steady-state error |
| fast_sines | fast | sines | sines while moving fast |
| hold_arbitrary, slow_arbitrary | hold, slow | arbitrary | $R^2$ of every wrench component and joint torque |
| excite_free | excite | none, 40 s | the dynamics model check only (three sines per joint, 0.09 to 0.91 Hz, up to 0.43 rad and 0.6 to 0.9 rad/s); not scored |


## Protocol

1. [run_ur5_benchmark.py](run_ur5_benchmark.py) launches the UR5 MPC headless, spawns a joint state broadcaster and every estimator of [ur5_estimators.yaml](ur5_estimators.yaml) as controllers, and records every joint sample, the applied wrench and the estimators' wrench topics while it sends the joint targets and the wrench commands.
2. [tune_ur5_estimators.py](tune_ur5_estimators.py) replays the recordings with candidate tunings of every estimator and writes the best into `data/tuned_estimators.yaml`, whose values go into [ur5_estimators.yaml](ur5_estimators.yaml); the scenarios are then recorded again with the tuned controllers. The estimators claim no commands, so the joint samples do not depend on them, and the second recording checks the tuning on new samples.
3. [analyze_ur5_benchmark.py](analyze_ur5_benchmark.py) replays the recorded joint samples through every estimator with `external_force_estimator_replay` (the controllers' own code), once as recorded and once with sensor noise, then scores, plots and writes the results.
4. [compare_model_torque.py](compare_model_torque.py) checks the estimators' dynamics model against the plant: the joint torque MuJoCo measured against the torque the model predicts from the recorded motion and the applied wrench ([Dynamics model check](#dynamics-model-check)).

Details that matter for the numbers:

- Noise: MuJoCo's samples are exact, so the noisy replay adds white noise to every 1 kHz sample: 1e-5 rad, 0.01 rad/s and 0.2 N m. These values are assumptions, not measurements of a real UR5.
- Dropped samples: the joint state broadcaster's realtime publisher can drop samples (none in most of these recordings, 249 of 13,000 in slow_free; 0.4 to 0.8 % in an earlier recording). The replay fills them by linear interpolation, so it steps as the live controllers did; the live estimates differ from the replay by at most 0.025 N.
- Ground truth: MuJoCo reports the applied wrench for every sample in these recordings (97 to 99 % in earlier ones). Where it does not, the truth is the commanded profile delayed by the measured transport lag (0 to 1 ms), which matches 99.9 % or more of the reported samples of the step and pulse profiles. Event timings count from the applied onset.
- Recording: the runner starts the bag, waits until it has subscribed to the joint states, the ground truth and the estimators, and records 2 s more before the scenario starts, so the filters have settled by its start.
- Validity: the observer and the DKF mark a wrench invalid, and do not publish it, when more than `relativeProjectionErrorThreshold` (0.3) of their joint torque is left unexplained by any tool wrench, $\|\hat\tau - J^T \hat F\| / \|\hat\tau\|$; the wrench filters estimate the wrench itself and check only the smallest singular value of $J$. The figures show invalid samples as gaps. A consistency score applies the observer's check to every estimator's wrench, against the observer's joint torque.
- Off-axis peak: the largest norm of the force (torque) error over the components whose true value has been zero for at least 0.2 s, the threshold a contact detector would need to raise no false alarm ([docs/math/06_multiple_model.md](../docs/math/06_multiple_model.md#scoring-the-transients)).
- Tuning objective: the mean over the scenarios of the force RMSE plus the torque RMSE over 0.1 m (the ratio of the force and torque steps), plus the same mean of the off-axis peaks, on the noisy replay with other noise seeds than the analysis (`--objective rmse` leaves the peaks out). A compass search in the logarithm of each parameter, from the matched tuning and, for the Kalman filters, from the noise model (for the multiple model, a hold model of the noise model; for the IMM + ramp, also from the IMM's tuning with a ramp model of 15 rad/s and of 10 rad/s); a Kalman filter depends on the ratios of its noise parameters only, so $S_d$ (DKF) and $S_f$ (wrench KF) keep their values and set the scale. Per-joint parameters stay equal on every joint. The search and its result are in [results/tuning.md](results/tuning.md). The tuning saw the nine scenarios before the arbitrary ones were added.
- Model error: the noisy replay of hold_steps, slow_steps, fast_sines, fast_free and reversal_free again with the armature and the friction of every estimator scaled by 0.5 and by 1.5, an error the tuning did not see.
- Bandwidth against noise: each estimator is replayed on hold_steps with five tunings at the matched settings, 25 to 400 rad/s (the wrench KF's noise scaled by $(\omega_n / 100)^4$). A third family is the DKF tuned from the noise model instead ($\sigma_v$ = 0.01 rad/s, $S_p$ for the 0.2 N m torque noise), with $S_d$ from 0.01 to 1000. The tuned estimators are marked on the same plane.


## Results

The scenarios run with the tuned settings of [ur5_estimators.yaml](ur5_estimators.yaml); the bandwidth sweep under [Noise](#noise) compares the estimators at matched settings.

### Tuning

| Estimator | Objective before | Tuned |
| --- | --- | --- |
| Momentum observer | 5.82 | 5.11 |
| Momentum DKF | 5.50 | 4.31 |
| Momentum wrench KF | 6.88 | 4.72 |
| Momentum wrench KF, IMM | 6.15 | 3.58 |
| Momentum wrench KF, IMM + ramp | 3.48 | 3.43 |

The tuning objective (lower is better), RMSE plus off-axis peak, with the analysis' noise seeds; "before" is the previous [ur5_estimators.yaml](ur5_estimators.yaml): the three single-model estimators tuned for the RMSE alone, the IMM at its untuned start, and the IMM + ramp as the tuned IMM with a ramp model of 15 rad/s and 5 s.
The IMM + ramp was tuned on a later recording than the others, so its objective does not compare with theirs; on the recording of these results (the same nine scenarios), it is 5.05 for the observer, 4.37 for the DKF, 4.92 for the wrench KF, 3.52 for the IMM and 3.49 for the IMM + ramp.
The search and the per-scenario errors are in [results/tuning.md](results/tuning.md).

- Every estimator ends slower than when tuned for the RMSE alone: the observer's gain falls from 25 to 14 rad/s, the DKF rises in 103 ms instead of 65 ms, and the wrench KF's force in 51 to 68 ms instead of 15 to 22 ms. Fewer transients and less noise on the quiet axes pay for it: the force RMSE of the contact scenarios is 10 to 120 % higher than under the RMSE tuning, and the wrench KF's largest off-axis force at hold_steps falls from 10.5 to 3.2 N (with noise).
- The multiple model gains the most, 42 %: its hold model is quiet and slow (the torque prior at the lower end of the search, $\sigma_p$ = 0.032, $\sigma_v$ = 0.042 rad/s), its step model has 49 rad/s, and the mean durations are 0.71 s (step) and 58 s (hold).
- The IMM + ramp keeps about the IMM's hold and step models, with mean durations of 2 s (step, the upper end of the search) and 36 s (hold), and adds a ramp model of 19 rad/s with a mean duration of 0.61 s.
- Over the nine noisy scenarios of the tuning, the mean force RMSE and off-axis peak are 1.72 and 0.44 N for the IMM and 1.71 and 0.45 N for the IMM + ramp, against 1.83 and 1.05 N for the observer, 1.97 and 0.52 N for the DKF and 1.87 and 1.29 N for the wrench KF.

### Steps

![Wrench steps at the tool](results/hold_steps.png)

From 10 to 90 %, the observer rises in 140 to 147 ms and the DKF in 102 to 103 ms, with at most 0.6 % overshoot.
The wrench KF rises in 50 to 68 ms on the forces and 133 ms on the torque, with 3.0 to 4.3 % overshoot.
The multiple model reaches 10 % after 20 to 33 ms, while its step model takes over, then rises in 21 to 40 ms, with 0.3 to 6.8 % overshoot on the forces and 7.5 % on the torque; the IMM + ramp steps the same (0.2 to 7.8 % and 7.9 %).

At the edges of the steps the wrench KF still shows spikes on the axes that have no step, up to 3.1 N: its prior is set per wrench axis and so is not isotropic in joint space, and a step settles at different speeds along the joint directions it spans ([docs/math/04_momentum_wrench_kf.md](../docs/math/04_momentum_wrench_kf.md#cross-axis-transients)).
The multiple model's step model has the same bandwidth along every joint direction ([docs/math/06_multiple_model.md](../docs/math/06_multiple_model.md#step-model-prior)), and its largest error on the quiet axes is 0.63 N and 0.060 N m, against 1.05 N and 0.17 N m for the observer and 0.21 N and 0.13 N m for the DKF (clean; 0.90, 1.24 and 0.54 N with noise).

![Probabilities of the step and ramp models](results/model_probability.png)

The step model takes over at every edge of the applied wrench, above 0.5 for 14 to 92 ms in the IMM and for 17 to 116 ms in the IMM + ramp, whose step model has the longer mean duration, and stays below 0.001 elsewhere, with or without noise, also in free motion.
The ramp model stays below 0.1 at the steps and below 0.002 in free motion and on the ramp, and takes over on the sinusoids ([below](#sinusoids)).

The arm sways under the pushes, most under −20 N z (0.36 rad/s), which changes the joint torque $J^T F$ of a wrench fixed in the world: the observer and the DKF follow that change with a lag, while the wrench filters' states stay constant. From 0.3 s after its onset, the largest force error under −20 N z is 1.6 N for the observer, 1.3 N for the DKF, 0.07 N for the wrench KF and 0.06 N for the multiple models.

### Steady-state error

![Steady-state error of the force steps](results/step_errors.png)

The steady-state error comes from the model error and from the arm's motion.
The observer and the DKF estimate the joint torque $J^T F$, which changes as the arm moves under a wrench fixed in the world, and they track the change with a lag that their low bandwidth lengthens; the wrench filters estimate the wrench, which stays constant.
While the arm moves (slow_steps, 0.34 to 0.45 rad/s), the force error is 0.008 to 0.028 N for the wrench KF and 0.034 to 0.048 N for the multiple models, against 0.23 to 0.36 N for the observer and 0.21 to 0.32 N for the DKF; the torque error is 0.023 and 0.004 N m against 0.072 and 0.067 N m.
Under −20 N z at hold (0.36 rad/s of sway), the wrench filters' errors are 0.053 and 0.012 to 0.013 N, against 0.650 and 0.603 N.
Where the arm barely moves (+20 N x, −15 N y at hold), all settle within 0.042 to 0.112 N of the push, and within 0.034 N m of the 2 N m torque.

### Ramp and impacts

![Ramp and impacts at the tool](results/hold_ramp_pulses.png)

On the ramp (8.3 N/s), the force RMSE is 0.38 N for the observer, 0.35 N for the DKF, 0.23 N for the wrench KF and 0.51 to 0.52 N for the multiple models: a ramp is no step, the step model does not take over, and the slow hold model lags it.
Neither does the ramp model, whose probability stays below 0.002: the hold model's lag on this ramp is small against the momentum noise the filters are tuned for ([docs/math/06_multiple_model.md](../docs/math/06_multiple_model.md#switching)).
On impacts, the multiple models reach 86 % of the 30 N peak for the 50 ms impacts and 62 to 63 % for the 30 ms one, against 66 and 43 % for the wrench KF and 52 to 53 and 34 to 37 % for the observer and the DKF; of the 100 ms one, the wrench filters reach 98 %, the observer and the DKF 77 and 83 %.
They detect 5 N after 21 to 23 ms, against 16 to 18 ms for the observer, 24 to 26 ms for the DKF and 20 to 22 ms for the wrench KF, and undershoot by about 1 N after the impact.

### Sinusoids

![Sinusoidal force at the tool](results/hold_sines.png)

| Amplitude ratio / phase | 2 Hz | 5 Hz | 10 Hz |
| --- | --- | --- | --- |
| Momentum observer | 0.77 / −42° | 0.45 / −72° | 0.24 / −97° |
| Momentum DKF | 0.88 / −45° | 0.50 / −97° | 0.18 / −136° |
| Momentum wrench KF | 0.98 / −34° | 0.71 / −89° | 0.25 / −136° |
| Momentum wrench KF, IMM | 1.04 / −28° | 0.93 / −59° | 0.05 / −163° |
| Momentum wrench KF, IMM + ramp | 1.15 / −25° | 0.95 / −59° | 0.05 / −162° |

The multiple models follow the sines up to 5 Hz best, and nearly ignore the 10 Hz one; their force RMSE on hold_sines is the lowest, 3.57 N (IMM) and 3.52 N (IMM + ramp) against 3.71 to 4.19 N.
At 0.5 Hz the IMM follows the sine in steps: its hold model lags, and the step model takes over in bursts where the lag has grown, for an error of 1.83 N against 1.01 to 1.52 N for the single filters.
In the IMM + ramp the ramp model takes over there instead (above 0.5 for 43 % of the time, the step model never), which lowers the error to 1.01 N; the switches still move the estimate fast, up to 1.1 N in 10 ms against the IMM's 0.89 N, where the sine changes by 0.38 N and the single filters by 0.32 to 0.33 N (clean).
At 2 Hz the IMM + ramp overshoots by 15 %.

### Free motion and motion with contact

![Free-space motion](results/free_motion.png)

![Wrench while the arm moves](results/motion_interaction.png)

With exact joint samples, all five read less than 0.3 N RMS in free motion.
In fast_free the observer reads up to 0.86 N, once per period of the motion: its 27 Hz velocity filter delays the momentum ([docs/math/01_momentum_model.md](../docs/math/01_momentum_model.md)).
With noise, the multiple models read 0.08 to 0.10 N RMS and at most 0.22 N, against 0.15 to 0.36 N RMS and up to 1.25 N for the others.
The MuJoCo plant differs from the estimators' model mostly by the armature and the shape of the Coulomb friction; the model-error replays below test larger errors.
While the arm moves, the steps and sines are estimated as well as at rest, and the wrench filters settle closer (see the steady-state error above).

### Model errors

With the estimators' friction and armature scaled by 0.5 or 1.5 (noisy replay), the force RMSE of the contact scenarios changes by 0.16 N or less.
In free motion the model error shows: in fast_free the observer, the DKF and the wrench KF read 0.63 to 0.80 N RMS and up to 1.77 to 2.31 N, the IMM 0.34 to 0.36 N RMS and up to 0.57 to 0.61 N.
Its slow hold model passes less of the error torques that change with the motion, and the step model does not take them for a contact.
The ramp model does: the error torques change smoothly with the motion, as a ramp of the wrench would, and the IMM + ramp reads up to 1.05 to 1.46 N in fast_free, against 0.57 to 0.61 N for the IMM, and up to 1.75 to 1.98 N on the axes without a force in fast_sines, against 1.36 to 1.43 N.
With its ramp model off, the IMM + ramp's tuning reads up to 0.56 to 0.59 N in fast_free and 1.45 to 1.53 N in fast_sines, so the ramp model, not the tuning, makes the difference; the tuning sees no model error, so it could not weigh it.
The table is in [results/results.md](results/results.md#robustness-to-model-errors-noisy-force-rmse--largest-off-axis-force-error-n).

### Noise

![Bandwidth against noise](results/bandwidth_noise.png)

![Force RMSE of each scenario](results/rmse.png)

The filters differ most in how noise passes (derivations in [docs/math/05_comparison.md](../docs/math/05_comparison.md)): the observer passes momentum noise at its gain, the Kalman filters roll it off.
With the assumed sensor noise:

- Tuned, the force noise at rest is 0.22 N for the observer, 0.16 N for the DKF, 0.20 N for the wrench KF and 0.07 N for both multiple models, which also rise fastest (27 ms against 68 to 144 ms on +20 N x): their fast models are on only after a change, so they are not limited to the trade-off of a single filter.
- At the same bandwidth, the DKF is 3.1 times less noisy than the observer and the wrench KF 2.2 times (100 rad/s: 2.61, 0.84 and 1.17 N).
- At the same noise, the Kalman filters are faster, most at low bandwidth: the observer at 25 rad/s rises in 84 ms with 0.67 N of noise, the DKF at 100 rad/s in 21 ms with 0.84 N.
- The wrench KF at matched settings is noisier than the DKF at the same rise time (1.17 N against 0.84 N at 21 ms). A linearized model of both filters at the home pose puts the difference in the velocity noise, which enters the momentum as $M n_v$, not in the torque noise: the wrench KF's prior is not isotropic in joint space, and neither is this noise. Tuned, it lies on the DKF's curve (0.20 N at 68 ms).
- The tuned observer lies below its matched curve: its 27 Hz velocity filter also filters the noise, against 100 Hz in the sweep.
- The DKF tuned from the noise model trades worse on this plane than the matched DKF ($S_p$ = 0): 1.65 N at 19 ms against 0.84 N at 21 ms. Any $S_p$ slows the disturbance estimate; the velocity filter also colors the momentum noise that the noise model takes as white, which likely adds to the difference.

Without sensor noise the multiple models have the lowest force RMSE on the steps and the sines (1.84 to 1.85 N and 3.47 to 3.57 N), the observer on the impacts (3.58 N) and the wrench KF on the ramp (0.23 N).

### External joint torque

![External joint torque while the arm moves and is pushed](results/slow_steps_joint_torque.png)

The joint torque error follows the wrench error: on the steps its RMSE is 1.03 to 1.11 N m for the wrench KF, 1.05 to 1.14 N m for the multiple models and 1.20 to 1.39 N m for the observer and the DKF, and on the sines and the arbitrary wrench the multiple models are lowest (1.82 to 2.13 N m against 1.97 to 2.40 N m).
In free motion all of them read below 0.17 N m RMS clean and 0.21 N m with noise.
Every scenario has its figure, `results/<scenario>_joint_torque.png`; the tables are in [results/results.md](results/results.md#external-joint-torque-6-d-rmse-of-the-torque-vector-n-m).

### Validity and consistency

Every estimator marks every sample of every scenario valid, with and without noise.
The UR5 has six joints, so $J^T$ is square: away from a singularity every joint torque is the torque of exactly one tool wrench, and the observer's projection leaves nothing unexplained.
On a redundant arm the projection error is not zero, and the observer and the DKF drop the samples it exceeds the threshold on, while the wrench filters publish a wrench that explains only part of the joint torque.

Applied to the wrench filters' estimates against the observer's joint torque, the observer's check passes on 75 to 96 % of the samples of the steps, the ramp, the impacts and the arbitrary wrench at hold, 49 to 65 % on the sines, 20 to 77 % while moving with contact and 4 to 34 % in free motion (the DKF: 87 to 97 %, 79 %, 51 to 89 % and 17 to 45 %). These are differences of filtering, not of the model: the filters lag the observer differently, and without contact the observer's joint torque is small enough for any difference to exceed 30 % of it.

### Arbitrary wrench

![Arbitrary wrench at hold](results/hold_arbitrary.png)

On a wrench with jumps, kinks, square and sawtooth bursts, a chirp up to 6 to 12 Hz and held noise on all six axes, every estimator follows the parts below a few hertz; $R^2$ is 0.73 to 0.92 per force and torque component and 0.70 to 0.91 per joint torque.
The multiple models score highest or level on every force component (0.78 to 0.90), the single wrench KF lowest on the torques (0.75 to 0.87), and the DKF lowest on the forces (0.73 to 0.87).
Moving the arm slowly (slow_arbitrary) changes no $R^2$ by more than 0.05; per joint torque it is then 0.67 to 0.92.

### Dynamics model check

[compare_model_torque.py](compare_model_torque.py) predicts the motor torque of the recorded motion, $\mathrm{RNEA}(q, \dot q, \ddot q) + I_a \ddot q + \tau_f(\dot q) - J^T W$, with $\ddot q$ the backward difference of the recorded velocities (which lines it up with the torque sample) and $W$ the applied wrench, on the rigid-body dynamics of the estimators' URDF and two joint models:

- estimator model: the armature and friction of [ur5_estimators.yaml](ur5_estimators.yaml), $\tau_f = f_c \tanh(v/\epsilon) + f_v v$.
- MJCF model: the `armature`, `damping` and `frictionloss` of the plant's joints (0.022 kg m², 0.18 N m s/rad, 0.055 N m), the law MuJoCo applies while a joint slides: $\tau_f = \mathrm{frictionloss}\,\mathrm{sign}(v) + \mathrm{damping}\, v$.

Measured minus predicted is what an estimator with that model reads as external torque. The identified friction is the plant's ($f_c$ 0.055 N m, $f_v$ 0.18 to 0.20 N m s/rad), and the armature differs on two joints (0.040 and 0.003 against 0.022 kg m²).

![excite_free model torque](results/model_torque_excite_free.png)

- Both models follow the plant: RMS of measured minus predicted while moving 0.00 to 0.01 N m for the estimator model and 0.00 to 0.02 N m for the MJCF model in excite_free, 0.01 to 0.02 and 0.01 to 0.06 N m in fast_free, and 0.01 to 0.03 N m for both under the 25 N ramp ([results/model_torque.md](results/model_torque.md)).
- The smooth Coulomb law of the estimators fits MuJoCo's dry friction a little better than the sharp one of the MJCF model.
- What is left are spikes of up to two times `frictionloss` (0.1 N m) at the velocity reversals, where MuJoCo's dry friction holds the joint, and the armature errors, which the accelerations of this benchmark barely show.

So the errors of the estimators in this benchmark come from their dynamics (lag, the filters' models and the noise), not from a model mismatch; a plant with large stiction or friction the model lacks adds errors of that size.

### Compute

One update, including the dynamics (CRBA, Coriolis matrix, gravity, Jacobian), in the replay on an ARM64 machine: median and 99th percentile 6.0 and 7.5 µs for the observer, 9.2 and 11 µs for the DKF, 6.9 and 8.1 µs for the wrench KF, 11 and 13 µs for the IMM, which runs two wrench filters, and 25 and 29 µs for the IMM + ramp, which runs three, the ramp filter with 18 states instead of 12.


## Running It

Build external_force_estimator and dynamics_mpc_controller (with its MuJoCo UR5) in one workspace; the Python scripts need numpy, matplotlib, PyYAML and Pinocchio's Python bindings, and rosbag2 with the MCAP storage.

```bash
source <workspace>/install/setup.bash
cd <workspace>/src/external_force_estimator/benchmark
python3 run_ur5_benchmark.py                          # every scenario, about 1 min each, into data/
python3 run_ur5_benchmark.py --scenarios hold_steps   # or some of them
python3 tune_ur5_estimators.py                        # optional: tunes every estimator on every recorded scenario, hours
python3 analyze_ur5_benchmark.py                      # replays, metrics and figures into results/
python3 run_ur5_benchmark.py --scenarios excite_free  # the dynamics model check: recorded only when named
python3 compare_model_torque.py                       # results/model_torque.md, results/model_torque_<scenario>.png
```

`BENCHMARK_LIB_FOLDER` sets where the MPC builds its CppAD libraries (default `/tmp/ur5_force_estimator_benchmark`).
`data/` holds the recordings and the replays, and is not tracked.

To benchmark another estimator, add its controller to [ur5_estimators.yaml](ur5_estimators.yaml), to `ESTIMATORS` in [analyze_ur5_benchmark.py](analyze_ur5_benchmark.py) and its parameters to `SEARCH` and `STARTS` in [tune_ur5_estimators.py](tune_ur5_estimators.py), tune it, and record again.

The replay tool runs any estimator on recorded samples, with the parameter file of its controller:

```bash
ros2 run external_force_estimator external_force_estimator_replay --params estimators.yaml --input samples.csv \
  --output-prefix out/run --estimator my_observer:momentum_observer --estimator my_dkf:momentum_dkf
```

`samples.csv` has a header, then one row per sample: `t` [s] and `<joint>.position`, `<joint>.velocity`, `<joint>.effort` for every joint.
It writes `out/run_<controller>.csv` per estimator: `t`, the update time `update_us`, then the controller's state interfaces.


## Limits

- Simulation only: the plant is close to the estimators' model ([Dynamics model check](#dynamics-model-check)), and the sensor noise is assumed white and independent. Hardware tests with a reference force sensor are still to do.
- One noise seed per scenario for the analysis and one for the tuning; the tuning holds for its objective and its assumed noise only, and the sweep covers hold_steps only.
- The objective sees no model error: the IMM + ramp, tuned without it, takes the model errors of fast motion for a wrench ([Model errors](#model-errors)).
- The objective weighs the off-axis peak as much as the RMSE; a lower weight gives faster estimators with larger transients (the RMSE-only tuning: rises of 15 to 85 ms, off-axis peaks up to 10 N).
- A single contact at the tool: no contact on the links, no singular configuration, and a non-redundant arm, so the projection check of the observer and the DKF never fails.
- The MPC does not respond the same way in every run: in one of three recordings of hold_steps it let wrist 2 swing to 1.7 rad/s under the 2 N m torque step, against 0.16 rad/s in the other two; the results use one of the other two.
- Steps while moving fast are left out: pushed by them, the fast motion reached the box of the MPC's scene, which the MPC keeps the arm away from, and showed one more large disturbance that the applied wrench does not explain.
