# UR5 Benchmark

A comparison of the estimators on a simulated UR5 that pushes against nothing and is pushed by known wrenches: MuJoCo applies a wrench profile at the tool while the inverse-dynamics MPC of [dynamics_mpc_controller](https://github.com/wei-hsuan-cheng/dynamics_mpc_controller) moves the arm, and the estimators run as controllers next to the MPC.
Every estimator sees the same 1 kHz joint samples; the ground truth is the wrench MuJoCo applied.

The full tables are in [results/results.md](results/results.md), the numbers in [results/metrics.json](results/metrics.json).


## Setup

- Plant: the UR5 MuJoCo model of dynamics_mpc_controller, with armature 0.022 kg m², damping 0.18 N m s/rad and friction loss 0.055 N m on every joint, at a 0.2 ms step, controlled by the inverse-dynamics MPC at 1 kHz.
- Estimators ([ur5_estimators.yaml](ur5_estimators.yaml)): the model of the MPC, with its identified armature (0.003 to 0.040 kg m²) and friction (Coulomb 0.055 N m, viscous 0.18 to 0.20 N m s/rad), so they see the same model error against the plant as the MPC; all at 1 kHz, `velocityFilterCutoffHz` 100.
- Tuning: the same bandwidth, 100 rad/s (16 Hz): the momentum observer by `observerGains`, the DKF by $S_d = \omega_n^4 \sigma_p^2 h$ = 0.1 with $\sigma_p$ = 1e-3, $S_p$ = 0 ([docs/momentum_dkf.md](../docs/momentum_dkf.md)).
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
| slow_steps | slow | steps | steps while moving |
| fast_sines | fast | sines | sines while moving fast |


## Protocol

1. [run_ur5_benchmark.py](run_ur5_benchmark.py) launches the UR5 MPC headless, spawns a joint state broadcaster and every estimator of [ur5_estimators.yaml](ur5_estimators.yaml) as controllers, and records every joint sample, the applied wrench and the estimators' wrench topics while it sends the joint targets and the wrench commands.
2. [analyze_ur5_benchmark.py](analyze_ur5_benchmark.py) replays the recorded joint samples through every estimator with `external_force_estimator_replay` (the controllers' own code), once as recorded and once with sensor noise, then scores, plots and writes the results.

Details that matter for the numbers:

- Noise: MuJoCo's samples are exact, so the noisy replay adds white noise to every 1 kHz sample: 1e-5 rad, 0.01 rad/s and 0.2 N m. These values are assumptions, not measurements of a real UR5.
- Dropped samples: the joint state broadcaster's realtime publisher drops 1 to 2.5 % of the samples. The replay fills them by linear interpolation, so it steps as the live controllers did; the live estimates match the replay to 0.06 N RMS or better in every scenario, and differ by up to 3 N only around the few longer stalls of the simulation.
- Ground truth: MuJoCo reports the applied wrench for 97 to 99 % of the samples. Between them, the truth is the commanded profile delayed by the measured transport lag (0 to 2 ms), which matches about 99 % of the reported samples of the step and pulse profiles. Event timings count from the applied onset.
- Bandwidth against noise: each estimator is replayed on hold_steps with five tunings, 25 to 400 rad/s. A third family is the DKF tuned from the noise model instead ($\sigma_v$ = 0.01 rad/s, $S_p$ for the 0.2 N m torque noise), with $S_d$ from 0.01 to 1000.


## Results

### Steps

![Wrench steps at the tool](results/hold_steps.png)

At the same bandwidth, the two estimators rise from 10 to 90 % in about the same time, 19 to 20 ms for the momentum observer and 21 ms for the DKF.
The observer is a first-order low-pass and responds at once; the DKF is a second-order Butterworth, starts later and overshoots by 4.5 to 5.8 %.
Both settle to the same steady-state error from the model error: 0.08 to 0.19 N on 15 to 20 N, 0.04 N m on 2 N m.

### Ramp and impacts

![Ramp and impacts at the tool](results/hold_ramp_pulses.png)

Both follow the ramp to within 0.15 N RMS.
On impacts the observer reaches 5 N 1 to 6 ms after the onset, the DKF 6 to 11 ms; both reach the 30 N peak for pulses of 50 ms or longer.
The short transients at 6.7 s of the ramp follow an 8.6 N m jump of the MPC's shoulder torque after a stall of the simulation: the live estimators show them too.

### Sinusoids

![Sinusoidal force at the tool](results/hold_sines.png)

The measured frequency responses follow the first-order and Butterworth curves of the tuning.
The DKF keeps the amplitude flat up to 5 Hz (1.000 against 0.968) and loses 7 % at 10 Hz against 13 % for the observer, but lags more: −27.5° against −18.0° at 5 Hz, −59° against −35° at 10 Hz.

### Free motion and motion with contact

![Free-space motion](results/free_motion.png)

![Wrench while the arm moves](results/motion_interaction.png)

With exact joint samples, both estimators read less than 0.1 N RMS in free motion, at most 0.35 N.
The MuJoCo plant differs from their model mostly by the armature and the shape of the Coulomb friction, so this does not test robustness to model errors: the friction and inertia errors of a real arm will dominate it.
While the arm moves, the steps and sines are estimated as well as at rest.

### Noise

![Bandwidth against noise](results/bandwidth_noise.png)

![Force RMSE of each scenario](results/rmse.png)

The two filters differ most in how noise passes (derivation in [docs/momentum_dkf.md](../docs/momentum_dkf.md)): the observer passes momentum noise at its gain, the DKF rolls it off.
With the assumed sensor noise:

- At the same bandwidth, the DKF's force noise at rest is 0.83 N against 2.67 N, 3.2 times lower, and its force RMSE is lower in every scenario (1.43 N against 2.76 N on hold_steps, 0.85 N against 2.6 N in free motion).
- At the same noise, the DKF is 2 to 3.5 times faster along the sweep: the observer at 25 rad/s rises in 86 ms with 0.68 N of noise, the DKF at 100 rad/s in 21 ms with 0.83 N.
- The DKF tuned from the noise model trades worse than the one tuned by bandwidth ($S_p$ = 0): 1.66 N against 0.83 N at a 20 ms rise. Any $S_p$ slows the disturbance estimate; the velocity filter also colors the momentum noise that the noise model takes as white, which likely adds to the difference.

Without sensor noise, the observer's force RMSE is lower in the step, sine and pulse scenarios (0.85 N against 1.18 N on hold_steps): the error there is the lag during the changes, and the observer's first-order response lags less.

### Compute

One update, including the dynamics (CRBA, Coriolis matrix, gravity, Jacobian), in the replay on an ARM64 virtual machine: 6.0 µs median and 18 µs at the 99th percentile for the observer, 8.3 µs and 26 µs for the DKF.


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
