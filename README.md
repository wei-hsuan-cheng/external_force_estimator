# External Force Estimator

ROS 2 Jazzy `ros2_control` estimators of the external forces on a robot, from its joint states alone.
Each estimator is a standalone controller: it claims joint states and no command, so it runs next to whatever controls the robot, and no controller has to compile it.


## Estimators

| Plugin | Model | Estimate |
| --- | --- | --- |
| `external_force_estimator/MomentumObserverController` | Generalized momentum observer of a fixed-base arm, with reflected inertia and joint friction | External joint torque, and the end-effector wrench that explains it (damped weighted least squares) |
| `external_force_estimator/MomentumDkfController` | Momentum disturbance Kalman filter: the same model, with the external joint torque as a random-walk state | The same, with the standard deviation of each |
| `external_force_estimator/MomentumWrenchKfController` | Momentum wrench Kalman filter: the same model, with the end-effector wrench in world-aligned axes as a random-walk state; optionally an interacting multiple model of a quiet hold model, a step model of the same bandwidth along every joint direction and, optionally, a ramp model that also estimates the wrench rate | The wrench and the joint torque it explains, with the standard deviation of each |

The package depends on Pinocchio and ros2_control only, and reads the robot URDF at runtime.
Each estimator has a page, [docs/momentum_observer.md](docs/momentum_observer.md), [docs/momentum_dkf.md](docs/momentum_dkf.md) and [docs/momentum_wrench_kf.md](docs/momentum_wrench_kf.md), and the derivations are in [docs/math/](docs/math/README.md).
The [UR5 benchmark](benchmark/README.md) compares them in MuJoCo under an assumed sensor noise: at the same bandwidth, the DKF is 3.1 times less noisy than the observer and the wrench KF 2.2 times.
Each tuned for the lowest wrench error and transients on the axes without a wrench, the wrench KF as a multiple model has the lowest of both (1.72 and 0.42 N over the nine scenarios, against 1.84 to 1.98 and 0.51 to 1.27 N), the least noise and the fastest steps; the single wrench KF settles closer than the observer and the DKF while the arm moves, but leaves transients on the other axes at wrench steps.
With a ramp model as well, the multiple model follows a slow sinusoid closer, but takes the error torques of the model in fast motion for a wrench.


## Build

In a ROS 2 Jazzy workspace:

```bash
mkdir -p ~/estimator_ws/src
cd ~/estimator_ws
git clone https://github.com/wei-hsuan-cheng/external_force_estimator.git src/external_force_estimator
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to external_force_estimator --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Tests: build with `-DBUILD_TESTING=ON`, then `colcon test --packages-select external_force_estimator` and `colcon test-result --verbose`.


## Controller Configuration

Register the controller with the controller manager and give it its parameters, for example for a UR5:

```yaml
controller_manager:
  ros__parameters:
    update_rate: 1000
    momentum_observer:
      type: external_force_estimator/MomentumObserverController

momentum_observer:
  ros__parameters:
    update_rate: 1000
    urdfFile: /path/to/ur5.urdf
    jointNames: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint, wrist_1_joint, wrist_2_joint, wrist_3_joint]
    endEffectorFrame: tool0
    armature: [0.04, 0.003, 0.023, 0.024, 0.021, 0.022]  # reflected inertia [kg m^2]
    jointFriction:
      fc: [0.055, 0.055, 0.055, 0.055, 0.055, 0.055]  # Coulomb [N m]
      fv: [0.18, 0.20, 0.18, 0.18, 0.18, 0.18]        # viscous [N m/(rad/s)]
    observerGains: [100.0, 100.0, 100.0, 100.0, 100.0, 100.0]
    velocityFilterCutoffHz: 100.0
    topic: /estimated_ee_wrench
    publishRate: 50.0
```

The parameter schema, with every default and unit, is [config/momentum_observer_parameter.yaml](config/momentum_observer_parameter.yaml).
The DKF (`type: external_force_estimator/MomentumDkfController`) takes the same parameters without `observerGains`, plus its noise model ([config/momentum_dkf_parameter.yaml](config/momentum_dkf_parameter.yaml), tuning in [docs/momentum_dkf.md](docs/momentum_dkf.md#configuration)).
The wrench KF (`type: external_force_estimator/MomentumWrenchKfController`) takes the DKF's model and momentum noise parameters, and the noise of the wrench instead of the projection parameters ([config/momentum_wrench_kf_parameter.yaml](config/momentum_wrench_kf_parameter.yaml), tuning in [docs/momentum_wrench_kf.md](docs/momentum_wrench_kf.md#configuration)).
It is a build-time schema for `generate_parameter_library`, not a runtime configuration.
Every joint in `jointNames` needs `position`, `velocity` and `effort` state interfaces; the order of `jointNames` is free, and every per-joint array follows it.
URDF joints that are not listed are locked at zero.

The effort state is taken as the motor torque.
The observer therefore subtracts the torque that overcomes the joint friction, and the reflected inertia belongs in `armature`: both should be the values of the dynamics model of the arm's controller.
Torque-sensor bias goes in `torqueBias`.

The estimator restarts from the measured state at each activation: the estimate starts at zero and reaches the external torque of each joint with the time constant `1 / observerGains` (the DKF: with its bandwidth).


## Outputs

The valid estimates are published as `geometry_msgs/WrenchStamped` on `topic`, in `endEffectorFrame` (`frame_id`), at up to `publishRate`.
The wrench is the force and torque at the frame's origin, in the frame's axes (Pinocchio `LOCAL`).

Every update also writes these state interfaces, as `<controller name>/<interface>`, so another controller can claim them:

| Interface | Meaning |
| --- | --- |
| `wrench.force.{x,y,z}`, `wrench.torque.{x,y,z}` | the end-effector wrench [N, N m] |
| `valid` | 1 if the wrench explains the external torque, else 0 |
| `diagnostics.residual_norm` | norm of the external joint torque [N m] |
| `diagnostics.jacobian_sigma_min`, `diagnostics.jacobian_condition_number` | conditioning of the end-effector Jacobian |
| `diagnostics.projection_error`, `diagnostics.relative_projection_error` | what the wrench leaves unexplained, absolute [N m] and relative |
| `external_torque.<joint>` | external torque on each joint of `jointNames` [N m] |

The Kalman filters also export the standard deviations under their noise model:

| Interface | Meaning |
| --- | --- |
| `wrench_std.force.{x,y,z}`, `wrench_std.torque.{x,y,z}` | standard deviation of the wrench [N, N m] |
| `diagnostics.normalized_innovation_squared` | $e^T S^{-1} e$ of the last update; its mean is the joint count when the noise model is right |
| `diagnostics.step_probability` | probability of the step model of the wrench KF run as a multiple-model filter; 0 otherwise |
| `diagnostics.ramp_probability` | probability of its ramp model; 0 without one |
| `external_torque_std.<joint>` | standard deviation of the external torque of each joint [N m] |

The estimate is invalid when the Jacobian is singular or when more than `relativeProjectionErrorThreshold` of the external torque is not a wrench at the end effector, for example a contact on the forearm.
The external joint torque stays meaningful in that case.
The wrench KF has no projection: its external torque is the one its wrench explains, its projection errors are zero, and its estimate is invalid only near a singular configuration (`sigmaMinThreshold`).


## Replay and Benchmark

`external_force_estimator_replay` runs estimators offline on recorded joint samples, with the parameter file of their controllers, so several estimators or tunings can be compared on the same data:

```bash
ros2 run external_force_estimator external_force_estimator_replay --params estimators.yaml --input samples.csv \
  --output-prefix out/run --estimator my_observer:momentum_observer --estimator my_dkf:momentum_dkf
```

The input and output formats are in [benchmark/README.md](benchmark/README.md#running-it), with the UR5 benchmark in MuJoCo that uses it.


## Adding an Estimator

Each estimator is a controller class of its own; which one runs is decided by which controller is loaded, not by a parameter.

1. Implement `ExternalForceEstimator` ([external_force_estimator.hpp](include/external_force_estimator/external_force_estimator.hpp)): `configure()` declares and reads the estimator's own parameters and fills the common settings, then `reset()` and `update()` give an `ExternalWrenchEstimate`.
2. Give it a parameter schema in `config/`, and its `generate_parameter_library` target in [CMakeLists.txt](CMakeLists.txt).
3. Return it by name from `makeExternalForceEstimator()` ([external_force_estimator.cpp](src/external_force_estimator.cpp)).
4. Add a controller class that passes that name to `ExternalForceEstimatorController` ([external_force_estimator_controller.hpp](include/external_force_estimator/external_force_estimator_controller.hpp)), export it with `PLUGINLIB_EXPORT_CLASS`, and register it in [external_force_estimator_plugin.xml](external_force_estimator_plugin.xml).

The controller base reads the joints, exports the state interfaces and publishes the wrench for every estimator.
