# UR5 Benchmark

A comparison of the estimators on a simulated UR5 that pushes against nothing and is pushed by known wrenches: MuJoCo applies a wrench profile at the tool while the inverse-dynamics MPC of [dynamics_mpc_controller](https://github.com/wei-hsuan-cheng/dynamics_mpc_controller) moves the arm, and the estimators run as controllers next to the MPC.
Every estimator sees the same 1 kHz joint samples; the ground truth is the wrench MuJoCo applied.

The full tables are in [results/results.md](results/results.md), the numbers in [results/metrics.json](results/metrics.json).


## Setup

- Plant: the UR5 MuJoCo model of dynamics_mpc_controller, with armature 0.022 kg m², damping 0.18 N m s/rad and friction loss 0.055 N m on every joint, at a 0.2 ms step, controlled by the inverse-dynamics MPC at 1 kHz.
- Estimators ([ur5_estimators.yaml](ur5_estimators.yaml)): the model of the MPC, with its identified armature (0.003 to 0.040 kg m²) and friction (Coulomb 0.055 N m, viscous 0.18 to 0.20 N m s/rad), so they see the same model error against the plant as the MPC; all at 1 kHz.
- Multiple model: the wrench KF runs a second time as an interacting multiple model of a quiet hold model and a step model of the same bandwidth along every joint direction (`multipleModel`, [docs/math/06_multiple_model.md](../docs/math/06_multiple_model.md)).
- Tuning: each estimator is tuned for the lowest wrench error and off-axis peak under the assumed sensor noise, by [tune_ur5_estimators.py](tune_ur5_estimators.py) (below).
- Matched tuning, for the bandwidth sweep and as the tuner's start: the same bandwidth, 100 rad/s (16 Hz), for the momentum observer by `observerGains`, the DKF by $S_d = \omega_n^4 \sigma_p^2 h$ = 0.1 with $\sigma_p$ = 1e-3, $S_p$ = 0 ([docs/math/03_momentum_dkf.md](../docs/math/03_momentum_dkf.md)), and the wrench KF by the DKF's prior mapped to the wrench at the home pose, $S_d (JJ^T)^{-1}$ averaged over the force (1.25 N²/s) and the torque axes (0.13 (N m)²/s) ([docs/math/04_momentum_wrench_kf.md](../docs/math/04_momentum_wrench_kf.md)), all with a 100 Hz velocity filter.
- Wrench: applied at the `ur_arm_tool0` body, in world axes; compared in world axes.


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


## Protocol

1. [run_ur5_benchmark.py](run_ur5_benchmark.py) launches the UR5 MPC headless, spawns a joint state broadcaster and every estimator of [ur5_estimators.yaml](ur5_estimators.yaml) as controllers, and records every joint sample, the applied wrench and the estimators' wrench topics while it sends the joint targets and the wrench commands.
2. [tune_ur5_estimators.py](tune_ur5_estimators.py) replays the recordings with candidate tunings of every estimator and writes the best into `data/tuned_estimators.yaml`, whose values go into [ur5_estimators.yaml](ur5_estimators.yaml); the scenarios are then recorded again with the tuned controllers. The estimators claim no commands, so the joint samples do not depend on them, and the second recording checks the tuning on new samples.
3. [analyze_ur5_benchmark.py](analyze_ur5_benchmark.py) replays the recorded joint samples through every estimator with `external_force_estimator_replay` (the controllers' own code), once as recorded and once with sensor noise, then scores, plots and writes the results.

Details that matter for the numbers:

- Noise: MuJoCo's samples are exact, so the noisy replay adds white noise to every 1 kHz sample: 1e-5 rad, 0.01 rad/s and 0.2 N m. These values are assumptions, not measurements of a real UR5.
- Dropped samples: the joint state broadcaster's realtime publisher drops 0.4 to 0.8 % of the samples. The replay fills them by linear interpolation, so it steps as the live controllers did; the live estimates match the replay to 0.02 N RMS or better in every scenario, and differ by up to 0.43 N right after the few longer gaps.
- Ground truth: MuJoCo reports the applied wrench for 97 to 99 % of the samples. Between them, the truth is the commanded profile delayed by the measured transport lag (0 to 2 ms), which matches 98.8 % or more of the reported samples of the step and pulse profiles. Event timings count from the applied onset.
- Off-axis peak: the largest norm of the force (torque) error over the components whose true value has been zero for at least 0.2 s, the threshold a contact detector would need to raise no false alarm ([docs/math/06_multiple_model.md](../docs/math/06_multiple_model.md#scoring-the-transients)).
- Tuning objective: the mean over the scenarios of the force RMSE plus the torque RMSE over 0.1 m (the ratio of the force and torque steps), plus the same mean of the off-axis peaks, on the noisy replay with other noise seeds than the analysis. A compass search in the logarithm of each parameter, from the matched tuning and, for the Kalman filters, from the noise model (for the multiple model, a hold model of the noise model); a Kalman filter depends on the ratios of its noise parameters only, so $S_d$ (DKF) and $S_f$ (wrench KF) keep their values and set the scale. Per-joint parameters stay equal on every joint. The search and its result are in [results/tuning.md](results/tuning.md).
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

The tuning objective (lower is better), RMSE plus off-axis peak, with the analysis' noise seeds; "before" is the previous [ur5_estimators.yaml](ur5_estimators.yaml): the three single-model estimators tuned for the RMSE alone, and the multiple model at its untuned start.
The search and the per-scenario errors are in [results/tuning.md](results/tuning.md).

- Every estimator ends slower than when tuned for the RMSE alone: the observer's gain falls from 25 to 14 rad/s, the DKF rises in 103 ms instead of 65 ms, and the wrench KF's force in 51 to 68 ms instead of 15 to 22 ms. Fewer transients and less noise on the quiet axes pay for it: the force RMSE of the contact scenarios is 10 to 120 % higher than under the RMSE tuning, and the wrench KF's largest off-axis force at hold_steps falls from 10.5 to 3.1 N (with noise).
- The multiple model gains the most, 42 %: its hold model is quiet and slow (the torque prior at the lower end of the search, $\sigma_p$ = 0.032, $\sigma_v$ = 0.042 rad/s), its step model has 49 rad/s, and the mean durations are 0.71 s (step) and 58 s (hold).
- Over the nine noisy scenarios, the mean force RMSE and off-axis peak are 1.72 and 0.39 N for the multiple model, against 1.84 and 1.01 N for the observer, 1.98 and 0.46 N for the DKF and 1.87 and 1.21 N for the wrench KF.

### Steps

![Wrench steps at the tool](results/hold_steps.png)

From 10 to 90 %, the observer rises in 138 to 146 ms and the DKF in 102 to 103 ms, with at most 0.6 % overshoot.
The wrench KF rises in 51 to 68 ms on the forces and 133 ms on the torque, with 3.0 to 4.3 % overshoot.
The multiple model reaches 10 % after 20 to 33 ms, while its step model takes over, then rises in 21 to 40 ms, with 0.3 to 6.8 % overshoot on the forces and 7.6 % on the torque.

At the edges of the steps the wrench KF still shows spikes on the axes that have no step, up to 3.1 N: its prior is set per wrench axis and so is not isotropic in joint space, and a step settles at different speeds along the joint directions it spans ([docs/math/04_momentum_wrench_kf.md](../docs/math/04_momentum_wrench_kf.md#cross-axis-transients)).
The multiple model's step model has the same bandwidth along every joint direction ([docs/math/06_multiple_model.md](../docs/math/06_multiple_model.md#step-model-prior)), and its largest error on the quiet axes is 0.63 N and 0.057 N m, against 1.04 N and 0.28 N m for the observer and 0.21 N and 0.21 N m for the DKF (clean; 0.67, 1.20 and 0.52 N with noise).

![Probability of the step model](results/step_probability.png)

The step model takes over at every edge of the applied wrench, above 0.5 for 14 to 93 ms, and stays below 0.001 elsewhere, with or without noise, also in free motion.

The arm sways under the pushes, most under −20 N z (0.35 rad/s), which changes the joint torque $J^T F$ of a wrench fixed in the world: the observer and the DKF follow that change with a lag, while the wrench filters' states stay constant. From 0.3 s after its onset, the largest force error under −20 N z is 2.5 N for the observer, 2.0 N for the DKF, 1.4 N for the wrench KF and 0.53 N for the multiple model.

### Steady-state error

![Steady-state error of the force steps](results/step_errors.png)

The steady-state error comes from the model error and from the arm's motion.
The observer and the DKF estimate the joint torque $J^T F$, which changes as the arm moves under a wrench fixed in the world, and they track the change with a lag that their low bandwidth lengthens; the wrench filters estimate the wrench, which stays constant.
While the arm moves (slow_steps, 0.34 to 0.44 rad/s), the force error is 0.009 to 0.046 N for the wrench KF and 0.036 to 0.051 N for the multiple model, against 0.23 to 0.36 N for the observer and 0.21 to 0.32 N for the DKF; the torque error is 0.020 and 0.003 N m against 0.069 and 0.063 N m.
Under −20 N z at hold (0.35 rad/s of sway), the wrench filters' errors are 0.178 and 0.142 N, against 0.747 and 0.721 N.
Where the arm barely moves (+20 N x, −15 N y at hold), all four settle within 0.041 to 0.103 N of the push, and within 0.035 N m of the 2 N m torque.

### Ramp and impacts

![Ramp and impacts at the tool](results/hold_ramp_pulses.png)

On the ramp (8.3 N/s), the force RMSE is 0.40 N for the observer, 0.36 N for the DKF, 0.23 N for the wrench KF and 0.52 N for the multiple model: a ramp is no step, the step model does not take over, and the slow hold model lags it.
On impacts, the multiple model reaches 86 % of the 30 N peak for the 50 ms impacts and 62 % for the 30 ms one, against 66 and 43 % for the wrench KF and 52 to 53 and 33 to 36 % for the observer and the DKF; of the 100 ms one, the wrench filters reach 98 %, the observer and the DKF 78 and 83 %.
It detects 5 N after 22 ms, against 17 ms for the observer, 25 ms for the DKF and 21 ms for the wrench KF, and undershoots by about 1 N after the impact.
The observer's short transients near 5.9 s and 9.0 s of the ramp are in its live estimate too; in the previous recording such transients followed jumps of 13 to 15 N m of the MPC's shoulder-lift torque within 4 ms.

### Sinusoids

![Sinusoidal force at the tool](results/hold_sines.png)

| Amplitude ratio / phase | 2 Hz | 5 Hz | 10 Hz |
| --- | --- | --- | --- |
| Momentum observer | 0.77 / −42° | 0.45 / −72° | 0.24 / −96° |
| Momentum DKF | 0.88 / −45° | 0.50 / −97° | 0.18 / −135° |
| Momentum wrench KF | 0.98 / −34° | 0.71 / −89° | 0.25 / −136° |
| Momentum wrench KF, IMM | 1.04 / −28° | 0.93 / −60° | 0.05 / −162° |

The multiple model follows the sines up to 5 Hz best, and nearly ignores the 10 Hz one; its force RMSE on hold_sines is the lowest, 3.57 N against 3.71 to 4.19 N.

### Free motion and motion with contact

![Free-space motion](results/free_motion.png)

![Wrench while the arm moves](results/motion_interaction.png)

With exact joint samples, all four read less than 0.3 N RMS in free motion.
In fast_free the observer reads up to 0.86 N, once per period of the motion: its 27 Hz velocity filter delays the momentum ([docs/math/01_momentum_model.md](../docs/math/01_momentum_model.md)).
With noise, the multiple model reads 0.08 to 0.10 N RMS and at most 0.25 N, against 0.16 to 0.37 N RMS and up to 1.31 N for the others.
The MuJoCo plant differs from the estimators' model mostly by the armature and the shape of the Coulomb friction; the model-error replays below test larger errors.
While the arm moves, the steps and sines are estimated as well as at rest, and the wrench filters settle closer (see the steady-state error above).

### Model errors

With the estimators' friction and armature scaled by 0.5 or 1.5 (noisy replay), the force RMSE of the contact scenarios changes by 0.13 N or less.
In free motion the model error shows: in fast_free the observer, the DKF and the wrench KF read 0.62 to 0.82 N RMS and up to 1.90 to 2.43 N, the multiple model 0.33 to 0.37 N RMS and up to 0.58 to 0.69 N.
Its slow hold model passes less of the error torques that change with the motion, and the step model does not take them for a contact.
The table is in [results/results.md](results/results.md#robustness-to-model-errors-noisy-force-rmse--largest-off-axis-force-error-n).

### Noise

![Bandwidth against noise](results/bandwidth_noise.png)

![Force RMSE of each scenario](results/rmse.png)

The filters differ most in how noise passes (derivations in [docs/math/05_comparison.md](../docs/math/05_comparison.md)): the observer passes momentum noise at its gain, the Kalman filters roll it off.
With the assumed sensor noise:

- Tuned, the force noise at rest is 0.22 N for the observer, 0.16 N for the DKF, 0.21 N for the wrench KF and 0.09 N for the multiple model, which also rises fastest (27 ms against 68 to 145 ms on +20 N x): its fast model is on only after a change, so it is not limited to the trade-off of a single filter.
- At the same bandwidth, the DKF is 3.2 times less noisy than the observer and the wrench KF 2.3 times (100 rad/s: 2.64, 0.83 and 1.15 N).
- At the same noise, the Kalman filters are faster, most at low bandwidth: the observer at 25 rad/s rises in 84 ms with 0.67 N of noise, the DKF at 100 rad/s in 21 ms with 0.83 N.
- The wrench KF at matched settings is noisier than the DKF at the same rise time (1.15 N against 0.83 N at 21 ms). A linearized model of both filters at the home pose puts the difference in the velocity noise, which enters the momentum as $M n_v$, not in the torque noise: the wrench KF's prior is not isotropic in joint space, and neither is this noise. Tuned, it lies on the DKF's curve (0.21 N at 68 ms).
- The tuned observer lies below its matched curve: its 27 Hz velocity filter also filters the noise, against 100 Hz in the sweep.
- The DKF tuned from the noise model trades worse on this plane than the matched DKF ($S_p$ = 0): 1.63 N at 19 ms against 0.83 N at 21 ms. Any $S_p$ slows the disturbance estimate; the velocity filter also colors the momentum noise that the noise model takes as white, which likely adds to the difference.

Without sensor noise the multiple model has the lowest force RMSE on the steps and the sines (1.85 to 1.86 N and 3.52 to 3.57 N), the observer on the impacts (3.57 N) and the wrench KF on the ramp (0.23 N).

### Compute

One update, including the dynamics (CRBA, Coriolis matrix, gravity, Jacobian), in the replay on an ARM64 virtual machine: median and 99th percentile 6.1 and 18 µs for the observer, 8.5 and 28 µs for the DKF, 6.2 and 23 µs for the wrench KF, and 9.5 and 30 µs for the multiple model, which runs two wrench filters.


## Running It

Build external_force_estimator and dynamics_mpc_controller (with its MuJoCo UR5) in one workspace; the Python scripts need numpy, matplotlib, PyYAML and Pinocchio's Python bindings, and rosbag2 with the MCAP storage.

```bash
source <workspace>/install/setup.bash
cd <workspace>/src/external_force_estimator/benchmark
python3 run_ur5_benchmark.py                          # every scenario, about 1 min each, into data/
python3 run_ur5_benchmark.py --scenarios hold_steps   # or some of them
python3 tune_ur5_estimators.py                        # optional: tunes every estimator, about 40 min on 5 workers
python3 analyze_ur5_benchmark.py                      # replays, metrics and figures into results/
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

- Simulation only: the plant is close to the estimators' model, and the sensor noise is assumed white and independent. Hardware tests with a reference force sensor are still to do.
- One noise seed per scenario for the analysis and one for the tuning; the tuning holds for its objective and its assumed noise only, and the sweep covers hold_steps only.
- The objective weighs the off-axis peak as much as the RMSE; a lower weight gives faster estimators with larger transients (the RMSE-only tuning: rises of 15 to 85 ms, off-axis peaks up to 10 N).
- A single contact at the tool: no contact on the links, no singular configuration.
- Steps while moving fast are left out: pushed by them, the fast motion reached the box of the MPC's scene, which the MPC keeps the arm away from, and showed one more large disturbance that the applied wrench does not explain.
