# Dynamics model check

Joint torque MuJoCo measured against the torque each model predicts from the recorded motion and the applied wrench (compare_model_torque.py). RMS of measured - predicted [N m], over the samples moving (|v| >= 0.01 rad/s) and at rest.

## Parameters

| joint | armature est. / MJCF [kg m²] | Coulomb fc / frictionloss [N m] | viscous fv / damping [N m s/rad] | Stribeck as [N m] (MJCF: none) |
|---|---|---|---|---|
| 1 | 0.040 / 0.022 | 0.055 / 0.055 | 0.180 / 0.180 | 0.000 |
| 2 | 0.003 / 0.022 | 0.055 / 0.055 | 0.203 / 0.180 | 0.000 |
| 3 | 0.023 / 0.022 | 0.055 / 0.055 | 0.179 / 0.180 | 0.000 |
| 4 | 0.024 / 0.022 | 0.055 / 0.055 | 0.180 / 0.180 | 0.000 |
| 5 | 0.021 / 0.022 | 0.055 / 0.055 | 0.180 / 0.180 | 0.000 |
| 6 | 0.022 / 0.022 | 0.055 / 0.055 | 0.180 / 0.180 | 0.000 |

## excite_free

![excite_free](model_torque_excite_free.png)

| joint | at rest [%] | estimator, moving | estimator, at rest | MJCF, moving | MJCF, at rest |
|---|---|---|---|---|---|
| 1 | 6 | 0.01 | 0.03 | 0.02 | 0.05 |
| 2 | 7 | 0.01 | 0.04 | 0.02 | 0.04 |
| 3 | 6 | 0.01 | 0.04 | 0.01 | 0.05 |
| 4 | 7 | 0.01 | 0.03 | 0.01 | 0.04 |
| 5 | 6 | 0.00 | 0.03 | 0.01 | 0.04 |
| 6 | 7 | 0.00 | 0.03 | 0.00 | 0.03 |

## fast_free

![fast_free](model_torque_fast_free.png)

| joint | at rest [%] | estimator, moving | estimator, at rest | MJCF, moving | MJCF, at rest |
|---|---|---|---|---|---|
| 1 | 15 | 0.01 | 0.02 | 0.06 | 0.03 |
| 2 | 13 | 0.02 | 0.04 | 0.04 | 0.03 |
| 3 | 13 | 0.01 | 0.03 | 0.02 | 0.03 |
| 4 | 15 | 0.02 | 0.02 | 0.02 | 0.02 |
| 5 | 15 | 0.01 | 0.01 | 0.01 | 0.02 |
| 6 | 15 | 0.01 | 0.01 | 0.01 | 0.02 |

## hold_ramp

![hold_ramp](model_torque_hold_ramp.png)

| joint | at rest [%] | estimator, moving | estimator, at rest | MJCF, moving | MJCF, at rest |
|---|---|---|---|---|---|
| 1 | 35 | 0.01 | 0.02 | 0.01 | 0.02 |
| 2 | 32 | 0.01 | 0.02 | 0.02 | 0.02 |
| 3 | 38 | 0.01 | 0.02 | 0.01 | 0.03 |
| 4 | 30 | 0.03 | 0.02 | 0.03 | 0.03 |
| 5 | 44 | 0.02 | 0.03 | 0.02 | 0.04 |
| 6 | 100 | – | 0.00 | – | 0.00 |
