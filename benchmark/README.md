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

### Status, 2026-12-24

This section is interim: the multiple model, the off-axis peak and the model-error replays are not yet in the results below, which are the RMSE tuning of the three single-model estimators.
[results/interim/](results/interim/) replays the same recordings through all four estimators at the settings of [ur5_estimators.yaml](ur5_estimators.yaml), the multiple model at its untuned start (hold model: $\sigma_p$ = 0.016, $S_\tau$ = 0.13; step model: 150 rad/s; mean durations 0.05 and 1 s).

![Wrench steps at the home pose, all four estimators](results/interim/hold_steps.png)

| Noisy replay: force RMSE / off-axis peak [N] | Momentum observer | Momentum DKF | Momentum wrench KF | Momentum wrench KF, IMM |
| --- | --- | --- | --- | --- |
| hold_steps | 1.68 / 1.40 | 1.62 / 1.42 | 1.39 / 10.45 | 1.11 / 2.69 |
| slow_steps | 1.67 / 1.26 | 1.61 / 1.22 | 1.35 / 10.02 | 1.11 / 2.96 |
| fast_free | 0.47 / 1.80 | 0.41 / 1.28 | 0.73 / 2.33 | 0.24 / 1.66 |
| mean of the 9 scenarios | 1.64 / 1.40 | 1.61 / 1.30 | 1.32 / 3.86 | 1.11 / 1.64 |

Every scenario is in [results/interim/scores.md](results/interim/scores.md), with the [force RMSE](results/interim/rmse.png), [off-axis peak](results/interim/off_axis.png) and [step probability](results/interim/step_probability.png) figures.

- The multiple model removes the single wrench KF's spikes: at hold_steps without noise, the largest force on the axes without a wrench is 0.22 N against 10.21 N (observer 0.33 N, DKF 0.13 N).
- It responds once the step model takes over, after 8 to 14 ms, then rises in 5 to 14 ms, against 15 to 22 ms (force) and 136 ms (torque) for the single wrench KF and 64 to 85 ms for the observer and the DKF; it overshoots the force steps by 1 to 6 % and the torque step by 14 %.
- With noise it has the lowest force RMSE in six of the nine scenarios; the single wrench KF is lower on the sines and the pulses.
- Its noisy off-axis peaks at the steps, 2.7 and 3.0 N, are twice the observer's and the DKF's: noise spikes switch the step model on briefly.
- The tuner with the new objective ([results/tuning.md](results/tuning.md), [progress](results/interim/tuning_progress.png)) lowers every off-axis peak by slowing every estimator: the force RMSE of the contact scenarios rises by 10 to 120 %, 60 to 68 % for the multiple model, whose step bandwidth falls from 150 to 49 rad/s and hold torque prior to its lower bound. Its values are not applied: the weight of the peak against the RMSE is open.

### Tuning

| Estimator | Matched, 100 rad/s | Best matched bandwidth | Tuned |
| --- | --- | --- | --- |
| Momentum observer | 5.31 | 2.54 (20 rad/s) | 2.38 |
| Momentum DKF | 2.67 | 2.48 (50 to 70 rad/s) | 2.36 |
| Momentum wrench KF | 3.37 | 2.94 (50 rad/s) | 1.93 |

The tuning objective (lower is better) on the second recording, with the tuning's noise seeds; the matched tunings were swept from 15 to 100 rad/s.
The search and the per-scenario errors were in results/tuning.md, which now holds the search of the new objective ([Status](#status-2026-12-24)).

- The observer and the DKF gain 5 to 7 % over their best matched bandwidth, and end up with the same response: a slow pole that sets the rise, 25 rad/s for the observer (its gain) and 34 rad/s for the DKF, and a second pole near 200 rad/s, the observer's 32 Hz velocity filter and the DKF's damping by $S_p$ ($\omega_n$ = 83 rad/s, $\zeta$ = 1.42, [docs/math/03_momentum_dkf.md](../docs/math/03_momentum_dkf.md)).
- The wrench KF gains 34 %: its matched prior ties the torque bandwidth to the force bandwidth, and the tuning sets them apart, a torque prior of 2.8e-4 (N m)²/s against 1.25 N²/s for the force. Its force rises in 15 to 22 ms, its torque in 136 ms.
- The result depends on the objective: four of the nine scenarios are a slow ramp or have no contact, where the quietest estimator wins, and on the five others alone the matched DKF at 100 rad/s scores better than the tuned one (3.28 against 3.42).

### Steps

![Wrench steps at the tool](results/hold_steps.png)

From 10 to 90 %, the observer rises in 73 to 85 ms and the DKF in 64 to 66 ms, with at most 1.6 % and 0.4 % overshoot.
The wrench KF rises in 15 to 22 ms on the forces, with 0.8 to 2.1 % overshoot, and in 136 ms on the torque.

While a force is applied, the wrench KF's estimate is the smoothest, and at the edges of the steps it shows spikes on the axes that have no step; both come from estimating the wrench instead of the joint torques.
The arm sways under the pushes, which changes the joint torque $J^T F$ of a wrench fixed in the world: the observer and the DKF follow that change with a lag and wander by up to 1.0 N and 0.7 N under −20 N z, while the wrench KF, whose states stay constant, stays within 0.13 N.
Its prior, though, is set per wrench axis and so is not isotropic in joint space: a step settles at different speeds along the joint directions it spans, and the difference shows on the other axes, up to 3.1 N at the force steps.
At the torque step the slow torque state lags, and the fast force states take the joint torques meanwhile: up to 8.6 N on $f_y$ and 5.5 N on $f_x$.
The slow torque also raises its torque RMSE on hold_steps (0.133 N m against 0.100 N m for the DKF), although its force RMSE is the lowest (1.16 N against 1.56 N).
At the matched tuning the spikes reached 3 N and 1.5 N m; tuned, the torque spikes are smaller (0.09 N m) and the force spikes larger, since the RMSE counts them only for their short duration.
Off the axis of a step, the observer and the DKF stay within 0.5 N and 0.11 N m.
Two ways to remove the spikes, neither tried here: the full $S_F = S_d (JJ^T)^{-1}$ of one pose, which makes the wrench KF the DKF at that pose and gives up its separate force and torque bandwidths ([docs/math/04_momentum_wrench_kf.md](../docs/math/04_momentum_wrench_kf.md)), or an objective that also counts the error off the axis of a step.

### Steady-state error

![Steady-state error of the force steps](results/step_errors.png)

The steady-state error comes from the model error and from the arm's motion.
The observer and the DKF estimate the joint torque $J^T F$, which changes as the arm moves under a wrench fixed in the world, and they track the change with a lag that their low bandwidth lengthens; the wrench KF estimates the wrench, which stays constant.
While the arm moves (slow_steps, 0.34 to 0.44 rad/s), its force error is 0.008 to 0.086 N against 0.133 to 0.198 N for the observer and 0.117 to 0.180 N for the DKF, and its torque error 0.026 N m against 0.054 and 0.050 N m.
The arm also sways under the pushes when it holds, most under −20 N z (0.36 rad/s), where the wrench KF's error is 0.057 N against 0.414 N and 0.374 N.
Where the arm barely moves (+20 N x, −15 N y at hold), the three settle within 0.075 to 0.103 N of the push; all settle within 0.034 N m of the 2 N m torque.

### Ramp and impacts

![Ramp and impacts at the tool](results/hold_ramp_pulses.png)

On the ramp, the force RMSE is 0.26 N for the observer, which lags a ramp of 8.3 N/s by $a/K$ = 0.33 N, 0.21 N for the DKF and 0.11 N for the wrench KF.
On impacts, the wrench KF reaches 5 N 3 to 6 ms after the onset and 94 to 104 % of the 30 N peak.
The observer and the DKF reach 5 N after 10 to 12 ms, and 55 to 60 % of the peak for the 30 ms impact, 74 to 80 % for the 50 ms ones and 93 to 96 % for the 100 ms one.
The short transients near 6.1 s and 6.7 s of the ramp follow jumps of 13 N m and 15 N m of the MPC's shoulder-lift torque within 4 ms: the live estimators show them too.

### Sinusoids

![Sinusoidal force at the tool](results/hold_sines.png)

The observer and the DKF keep 0.91 and 0.94 of the amplitude at 2 Hz, 0.67 and 0.73 at 5 Hz (−56° and −54°), and 0.40 and 0.45 at 10 Hz.
The wrench KF keeps 0.97 at 5 Hz (−24°) and 0.86 at 10 Hz (−47°), and its force RMSE on hold_sines is 1.87 N against 3.20 N and 3.16 N.

### Free motion and motion with contact

![Free-space motion](results/free_motion.png)

![Wrench while the arm moves](results/motion_interaction.png)

With exact joint samples, all three read less than 0.3 N RMS in free motion.
In fast_free the observer reads up to 1.0 N, once per period of the motion: its 32 Hz velocity filter delays the momentum ([docs/math/01_momentum_model.md](../docs/math/01_momentum_model.md)), and with a 95 Hz filter the same observer reads 0.08 N RMS and at most 0.21 N.
The wrench KF shows short peaks of 0.3 to 0.5 N at the joint reversals, where MuJoCo's friction differs from the model's tanh law, and its fast force response passes them.
The MuJoCo plant differs from the estimators' model mostly by the armature and the shape of the Coulomb friction, so this does not test robustness to model errors: the friction and inertia errors of a real arm will dominate it.
While the arm moves, the steps and sines are estimated as well as at rest, and the wrench KF settles closer (see the steady-state error above).

### Noise

![Bandwidth against noise](results/bandwidth_noise.png)

![Force RMSE of each scenario](results/rmse.png)

The filters differ most in how noise passes (derivations in [docs/math/05_comparison.md](../docs/math/05_comparison.md)): the observer passes momentum noise at its gain, the Kalman filters roll it off.
With the assumed sensor noise:

- Tuned, the force noise at rest is 0.39 N for the observer, 0.40 N for the DKF and 0.72 N for the faster wrench KF, which has the lowest force RMSE in the five contact scenarios (1.39 N on hold_steps against 1.62 N and 1.68 N) and the highest on the ramp and in free motion (0.72 to 0.74 N against 0.39 to 0.49 N).
- At the same bandwidth, the DKF is 3.2 times less noisy than the observer and the wrench KF 2.2 times (100 rad/s: 2.66, 0.84 and 1.19 N).
- At the same noise, the Kalman filters are faster along the sweep, the DKF by 2.0 to 3.4 times and the wrench KF by 1.3 to 2.7 times, most at low bandwidth: the observer at 25 rad/s rises in 84 ms with 0.67 N of noise, the DKF at 100 rad/s in 21 ms with 0.84 N.
- The wrench KF at matched settings is noisier than the DKF at the same rise time (1.19 N against 0.84 N at 21 ms). A linearized model of both filters at the home pose gives the same ratio (0.79 N against 0.55 N) and puts the difference in the velocity noise, which enters the momentum as $M n_v$ (0.75 N against 0.49 N), not in the torque noise (0.22 N against 0.23 N): the wrench KF's prior is not isotropic in joint space, and neither is this noise. Tuned, it lies below the DKF's curve: 0.72 N at a 22 ms rise, against 0.79 N for the matched DKF.
- The tuned observer and DKF lie above their matched curves, because a step's rise and the noise at rest do not show all the objective counts: the tuned DKF is nearly as quiet in the four quiet scenarios as the matched DKF at 50 rad/s (objective 1.03 against 0.97) and as accurate in the five contact scenarios as at 70 rad/s (3.42 against 3.42).
- The DKF tuned from the noise model trades worse on this plane than the matched DKF ($S_p$ = 0): 1.66 N against about 0.9 N at a 20 ms rise. Any $S_p$ slows the disturbance estimate; the velocity filter also colors the momentum noise that the noise model takes as white, which likely adds to the difference.

Without sensor noise the wrench KF also has the lowest force RMSE in every scenario with contact (1.16 N on hold_steps against 1.56 N for the DKF and 1.63 N for the observer); the observer and the DKF are close, except on the ramp (0.26 N against 0.21 N) and in fast_free (0.27 N against 0.08 N).

### Compute

One update, including the dynamics (CRBA, Coriolis matrix, gravity, Jacobian), in the replay on an ARM64 virtual machine: 6.0 µs median and 18 µs at the 99th percentile for the observer, 8.4 µs and 28 µs for the DKF, 6.1 µs and 23 µs for the wrench KF.

## Running It

Build external_force_estimator and dynamics_mpc_controller (with its MuJoCo UR5) in one workspace; the Python scripts need numpy, matplotlib, PyYAML and Pinocchio's Python bindings, and rosbag2 with the MCAP storage.

```bash
source <workspace>/install/setup.bash
cd <workspace>/src/external_force_estimator/benchmark
python3 run_ur5_benchmark.py                          # every scenario, about 1 min each, into data/
python3 run_ur5_benchmark.py --scenarios hold_steps   # or some of them
python3 tune_ur5_estimators.py                        # optional: tunes every estimator, about 15 min on 5 workers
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
- A single contact at the tool: no contact on the links, no singular configuration.
- Steps while moving fast are left out: pushed by them, the fast motion reached the box of the MPC's scene, which the MPC keeps the arm away from, and showed one more large disturbance that the applied wrench does not explain.
