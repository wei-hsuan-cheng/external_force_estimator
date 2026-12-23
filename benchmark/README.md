# UR5 Benchmark

A comparison of the estimators on a simulated UR5 that pushes against nothing and is pushed by known wrenches: MuJoCo applies a wrench profile at the tool while the inverse-dynamics MPC of [dynamics_mpc_controller](https://github.com/wei-hsuan-cheng/dynamics_mpc_controller) moves the arm, and the estimators run as controllers next to the MPC.
Every estimator sees the same 1 kHz joint samples; the ground truth is the wrench MuJoCo applied.

The full tables are in [results/results.md](results/results.md), the numbers in [results/metrics.json](results/metrics.json).


## Setup

- Plant: the UR5 MuJoCo model of dynamics_mpc_controller, with armature 0.022 kg m², damping 0.18 N m s/rad and friction loss 0.055 N m on every joint, at a 0.2 ms step, controlled by the inverse-dynamics MPC at 1 kHz.
- Estimators ([ur5_estimators.yaml](ur5_estimators.yaml)): the model of the MPC, with its identified armature (0.003 to 0.040 kg m²) and friction (Coulomb 0.055 N m, viscous 0.18 to 0.20 N m s/rad), so they see the same model error against the plant as the MPC; all at 1 kHz, `velocityFilterCutoffHz` 100.
- Tuning: the same bandwidth, 100 rad/s (16 Hz): the momentum observer by `observerGains`, the DKF by $S_d = \omega_n^4 \sigma_p^2 h$ = 0.1 with $\sigma_p$ = 1e-3, $S_p$ = 0 ([docs/momentum_dkf.md](../docs/momentum_dkf.md)), and the wrench KF by the DKF's prior mapped to the wrench at the home pose, $S_d (JJ^T)^{-1}$ averaged over the force (1.25 N²/s) and the torque axes (0.13 (N m)²/s) ([docs/momentum_wrench_kf.md](../docs/momentum_wrench_kf.md)).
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
2. [analyze_ur5_benchmark.py](analyze_ur5_benchmark.py) replays the recorded joint samples through every estimator with `external_force_estimator_replay` (the controllers' own code), once as recorded and once with sensor noise, then scores, plots and writes the results.

Details that matter for the numbers:

- Noise: MuJoCo's samples are exact, so the noisy replay adds white noise to every 1 kHz sample: 1e-5 rad, 0.01 rad/s and 0.2 N m. These values are assumptions, not measurements of a real UR5.
- Dropped samples: the joint state broadcaster's realtime publisher drops 1 to 2.5 % of the samples. The replay fills them by linear interpolation, so it steps as the live controllers did; the live estimates match the replay to 0.04 N RMS or better in every scenario, and differ by up to 2 N only right after the few longer gaps.
- Ground truth: MuJoCo reports the applied wrench for about 99 % of the samples. Between them, the truth is the commanded profile delayed by the measured transport lag (0 to 1 ms), which matches 99.2 % or more of the reported samples of the step and pulse profiles. Event timings count from the applied onset.
- Bandwidth against noise: each estimator is replayed on hold_steps with five tunings, 25 to 400 rad/s (the wrench KF's noise scaled by $(\omega_n / 100)^4$). A third family is the DKF tuned from the noise model instead ($\sigma_v$ = 0.01 rad/s, $S_p$ for the 0.2 N m torque noise), with $S_d$ from 0.01 to 1000.


## Results

### Steps

![Wrench steps at the tool](results/hold_steps.png)

At the same bandwidth, the three estimators rise from 10 to 90 % in about the same time: 19 to 20 ms for the momentum observer, 20 to 22 ms for the DKF and 20 to 21 ms for the wrench KF.
The observer is a first-order low-pass and responds at once; the Kalman filters are second-order, start later and overshoot, the DKF by 4.9 to 6.0 %, the wrench KF by 2.9 to 4.1 %.
The wrench KF also shows transients on the other axes at each step, up to 3 N and 1.5 N m, which raise its torque RMSE (0.105 N m against 0.076 N m for the DKF on hold_steps).
Its prior is diagonal in the wrench, so in joint space it is not: at the home pose, its bandwidth ranges from 83 to 186 rad/s over the joint directions, and a step along one axis settles at different speeds along the joint directions it spans.
The observer and the DKF have the same bandwidth along every joint direction: off the axis of the step, their errors stay below 0.31 N and 0.09 N m.

### Steady-state error

![Steady-state error of the force steps](results/step_errors.png)

The steady-state error comes from the model error and from the arm's motion.
The observer and the DKF estimate the joint torque $J^T F$, which changes as the arm moves under a wrench fixed in the world, and they track the change with a lag; the wrench KF estimates the wrench, which stays constant.
While the arm moves (slow_steps, 0.34 to 0.44 rad/s), its error is 2 to 9 times lower: 0.008 to 0.039 N against 0.042 to 0.087 N for the observer and 0.055 to 0.102 N for the DKF.
The arm also sways under the pushes when it holds, most under −20 N z (0.36 rad/s), where the wrench KF's error is 0.054 N against 0.162 N and 0.199 N.
Where the arm barely moves (+20 N x, −15 N y at hold), the three settle within 0.07 to 0.12 N of the push; all settle within 0.04 N m of the 2 N m torque.

### Ramp and impacts

![Ramp and impacts at the tool](results/hold_ramp_pulses.png)

All three follow the ramp to within 0.15 N RMS.
On impacts the observer reaches 5 N 2 to 4 ms after the onset, the wrench KF 5 to 7 ms and the DKF 7 to 8 ms; all reach the 30 N peak, within 2 % for the 30 ms pulse.
The short transients near 8.9 s of the ramp follow a 17 N m jump of the MPC's shoulder torque within 4 ms: the live estimators show them too.

### Sinusoids

![Sinusoidal force at the tool](results/hold_sines.png)

The measured frequency responses follow the first-order and second-order curves of the tuning.
The DKF keeps the amplitude flat up to 5 Hz (1.000 against 0.968) and loses 7 % at 10 Hz against 13 % for the observer, but lags more: −27.5° against −18.0° at 5 Hz, −59° against −35° at 10 Hz.
The wrench KF lies between the two along x, 0.996 and −25.1° at 5 Hz, 0.915 and −54° at 10 Hz, and its cross-axis response adds a torque error of 0.079 N m RMS, against 0.014 N m for the DKF.

### Free motion and motion with contact

![Free-space motion](results/free_motion.png)

![Wrench while the arm moves](results/motion_interaction.png)

With exact joint samples, all three read less than 0.1 N RMS in free motion, at most 0.35 N.
The MuJoCo plant differs from their model mostly by the armature and the shape of the Coulomb friction, so this does not test robustness to model errors: the friction and inertia errors of a real arm will dominate it.
While the arm moves, the steps and sines are estimated as well as at rest, and the wrench KF settles closer (see the steady-state error above).

### Noise

![Bandwidth against noise](results/bandwidth_noise.png)

![Force RMSE of each scenario](results/rmse.png)

The filters differ most in how noise passes (derivation in [docs/momentum_dkf.md](../docs/momentum_dkf.md)): the observer passes momentum noise at its gain, the Kalman filters roll it off.
With the assumed sensor noise:

- At the same bandwidth, the force noise at rest is 2.65 N for the observer, 0.78 N for the DKF and 1.13 N for the wrench KF, and both Kalman filters have a lower force RMSE than the observer in every scenario (2.76, 1.46 and 1.59 N on hold_steps; 2.6, 0.85 and 1.17 N in free motion).
- At the same noise, the Kalman filters are faster along the sweep, the DKF by 2.2 to 3.5 times and the wrench KF by 1.3 to 2.7 times, most at low bandwidth: the observer at 25 rad/s rises in 84 ms with 0.67 N of noise, the DKF at 100 rad/s in 21 ms with 0.78 N.
- The wrench KF is noisier than the DKF at the same rise time (1.13 N against 0.78 N at 21 ms). A linearized model of both filters at the home pose gives the same ratio (0.79 N against 0.55 N) and puts the difference in the velocity noise, which enters the momentum as $M n_v$ (0.75 N against 0.49 N), not in the torque noise (0.22 N against 0.23 N): the wrench KF's prior is not isotropic in joint space, and neither is this noise. With the full $S_F = S_d (JJ^T)^{-1}$ of one pose, the two filters would be the same at that pose.
- The DKF tuned from the noise model trades worse than the one tuned by bandwidth ($S_p$ = 0): 1.59 N against about 0.9 N at a 19 ms rise. Any $S_p$ slows the disturbance estimate; the velocity filter also colors the momentum noise that the noise model takes as white, which likely adds to the difference.

Without sensor noise, the observer's force RMSE is lower in the step, sine and pulse scenarios (0.83 N against 1.17 N for the DKF and 1.09 N for the wrench KF on hold_steps): the error there is the lag during the changes, and the observer's first-order response lags less.

### Compute

One update, including the dynamics (CRBA, Coriolis matrix, gravity, Jacobian), in the replay on an ARM64 virtual machine: 6.0 µs median and 18 µs at the 99th percentile for the observer, 8.4 µs and 26 µs for the DKF, 6.1 µs and 23 µs for the wrench KF.

## Running It

Build external_force_estimator and dynamics_mpc_controller (with its MuJoCo UR5) in one workspace; the Python scripts need numpy, matplotlib, PyYAML and Pinocchio's Python bindings, and rosbag2 with the MCAP storage.

```bash
source <workspace>/install/setup.bash
cd <workspace>/src/external_force_estimator/benchmark
python3 run_ur5_benchmark.py                          # every scenario, about 1 min each, into data/
python3 run_ur5_benchmark.py --scenarios hold_steps   # or some of them
python3 analyze_ur5_benchmark.py                      # replays, metrics and figures into results/
```

`BENCHMARK_LIB_FOLDER` sets where the MPC builds its CppAD libraries (default `/tmp/ur5_force_estimator_benchmark`).
`data/` holds the recordings and the replays, and is not tracked.

To benchmark another estimator, add its controller to [ur5_estimators.yaml](ur5_estimators.yaml) and to `ESTIMATORS` in [analyze_ur5_benchmark.py](analyze_ur5_benchmark.py), and record again.

The replay tool runs any estimator on recorded samples, with the parameter file of its controller:

```bash
ros2 run external_force_estimator external_force_estimator_replay --params estimators.yaml --input samples.csv \
  --output-prefix out/run --estimator my_observer:momentum_observer --estimator my_dkf:momentum_dkf
```

`samples.csv` has a header, then one row per sample: `t` [s] and `<joint>.position`, `<joint>.velocity`, `<joint>.effort` for every joint.
It writes `out/run_<controller>.csv` per estimator: `t`, the update time `update_us`, then the controller's state interfaces.


## Limits

- Simulation only: the plant is close to the estimators' model, and the sensor noise is assumed white and independent. Hardware tests with a reference force sensor are still to do.
- One noise seed per scenario, one tuning per estimator in the scenario tables; the sweep covers the tuning on hold_steps only.
- A single contact at the tool: no contact on the links, no singular configuration.
- Steps while moving fast are left out: pushed by them, the fast motion reached the box of the MPC's scene, which the MPC keeps the arm away from, and showed one more large disturbance that the applied wrench does not explain.
