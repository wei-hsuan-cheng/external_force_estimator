#!/usr/bin/env python3
"""Run the UR5 benchmark scenarios (scenarios.py) in MuJoCo and record them.

For each scenario: launch the inverse-dynamics MPC of dynamics_mpc_controller headless, spawn the estimators of
ur5_estimators.yaml as controllers next to it, record their output, every 1 kHz joint sample and the wrench MuJoCo
applied, while the arm follows the scenario's joint motion and MuJoCo pushes the tool. Writes <data>/<scenario>/:
joint_states.csv, ground_truth.csv (tool0 axes), live_<controller>.csv and scenario.json.

  source <workspace>/install/setup.bash
  python3 run_ur5_benchmark.py [--scenarios hold_steps fast_free ...] [--data benchmark/data]
"""
import argparse
import csv
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
import rosbag2_py
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
from mujoco_ros2_control.msg import MujocoExternalWrench
from ocs2_msgs.msg import DynamicsMpcTargets, MpcObservation, MpcState
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Float64MultiArray

sys.path.insert(0, str(Path(__file__).resolve().parent))
import scenarios  # noqa: E402

HERE = Path(__file__).resolve().parent
JOINTS = ['ur_arm_shoulder_pan_joint', 'ur_arm_shoulder_lift_joint', 'ur_arm_elbow_joint', 'ur_arm_wrist_1_joint',
          'ur_arm_wrist_2_joint', 'ur_arm_wrist_3_joint']
TOOL = 'ur_arm_tool0'
JOINT_STATES = '/bench_joint_state_broadcaster/joint_states'
GROUND_TRUTH = '/mujoco_ros2_control/external_wrench_visualization'
WRENCH_COMMAND = '/mujoco_ros2_control/external_wrench'
LIB_FOLDER = os.environ.get('BENCHMARK_LIB_FOLDER', '/tmp/ur5_force_estimator_benchmark')  # CppAD libraries
TARGET_HORIZON = 1.0  # [s]
TARGET_DT = 0.02


def stop(process, timeout=20):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def write_params(data):
    urdf = Path(get_package_share_directory('dynamics_mpc_controller')) / 'description' / 'ur5' / 'urdf' / 'ur5.urdf'
    text = (HERE / 'ur5_estimators.yaml').read_text().replace('@URDF_FILE@', str(urdf))
    path = data / 'ur5_estimators.yaml'
    path.write_text(text)
    return path


# Every estimator controller of ur5_estimators.yaml and its wrench topic.
LIVE = {name: entry['ros__parameters']['topic']
        for name, entry in yaml.safe_load((HERE / 'ur5_estimators.yaml').read_text()).items()
        if entry['ros__parameters']['type'].startswith('external_force_estimator/')}
ESTIMATORS = list(LIVE)


class Runner:
    def __init__(self, node):
        self.node = node
        self.observation = None
        node.create_subscription(MpcObservation, '/mpc_observation',
                                 lambda m: setattr(self, 'observation', m.time), qos_profile_sensor_data)
        self.wrench = node.create_publisher(MujocoExternalWrench, WRENCH_COMMAND, qos_profile_sensor_data)
        self.targets = node.create_publisher(DynamicsMpcTargets, '/mpc_targets', qos_profile_sensor_data)
        self.list_controllers = node.create_client(ListControllers, '/controller_manager/list_controllers')

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def controllers(self):
        if not self.list_controllers.service_is_ready():
            return {}
        future = self.list_controllers.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        result = future.result()
        return {c.name: c.state for c in result.controller} if result else {}

    def wait_for(self, condition, what, launch, timeout=300.0):
        deadline = time.monotonic() + timeout
        while not condition():
            self.spin(0.2)
            if launch.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f'{what} did not happen; see the launch log')

    def publish_wrench(self, w):
        msg = MujocoExternalWrench()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.body_name = TOOL
        msg.wrench_frame = 'world'
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = (float(x) for x in w[:3])
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = (float(x) for x in w[3:])
        self.wrench.publish(msg)

    def publish_target(self, motion, t0, t):
        msg = DynamicsMpcTargets()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.command_type = 'joint'
        msg.joint_names = JOINTS
        msg.joint_position_tracking_weights = Float64MultiArray(data=[20.0] * 6)
        msg.joint_velocity_tracking_weights = Float64MultiArray(data=[20.0] * 6)
        for k in range(int(round(TARGET_HORIZON / TARGET_DT)) + 1):
            tk = t + k * TARGET_DT
            q, v = motion(tk)
            msg.time_trajectory.append(t0 + tk)
            msg.state_trajectory.append(MpcState(value=[float(x) for x in np.concatenate([q, v])]))
        self.targets.publish(msg)


def bag_to_csv(bag, out):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    rows = {topic: [] for topic in types}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, types[topic])
        if topic == JOINT_STATES:
            index = [msg.name.index(j) for j in JOINTS]
            stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
            rows[topic].append([stamp] + [msg.position[i] for i in index] + [msg.velocity[i] for i in index] +
                               [msg.effort[i] for i in index])
        elif topic == WRENCH_COMMAND:
            continue
        else:
            stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
            w = msg.wrench
            rows[topic].append([stamp, w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z])

    def write(path, header, data):
        with open(path, 'w', newline='') as f:
            writer = csv.writer(f, lineterminator='\n')
            writer.writerow(header)
            writer.writerows(sorted(data, key=lambda r: r[0]))

    wrench_header = ['t', 'fx', 'fy', 'fz', 'tx', 'ty', 'tz']
    write(out / 'joint_states.csv', ['t'] + [f'{j}.position' for j in JOINTS] + [f'{j}.velocity' for j in JOINTS] +
          [f'{j}.effort' for j in JOINTS], rows.get(JOINT_STATES, []))
    write(out / 'ground_truth.csv', wrench_header, rows.get(GROUND_TRUTH, []))
    for name, topic in LIVE.items():
        write(out / f'live_{name}.csv', wrench_header, rows.get(topic, []))
    return {topic: len(r) for topic, r in rows.items()}


def run(runner, name, data, params):
    motion, wrench = scenarios.scenario(name)
    out = data / name
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    log = open(out / 'launch.log', 'w')
    launch = subprocess.Popen(
        ['ros2', 'launch', 'dynamics_mpc_controller', 'ur5.launch.py', 'rviz:=false', 'mujoco_headless:=true',
         'externalForceEstimator:=none', 'mujoco_publish_rate:=1000.0',
         f'libFolder:={LIB_FOLDER}'],
        start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
    bag = None
    try:
        runner.observation = None
        runner.wait_for(lambda: runner.observation is not None, 'the MPC observation', launch)
        runner.wait_for(lambda: runner.controllers().get('inverse_dynamics_mpc_controller') == 'active',
                        'the MPC activation', launch)
        spawner = subprocess.run(
            ['ros2', 'run', 'controller_manager', 'spawner', 'bench_joint_state_broadcaster', *ESTIMATORS,
             '-p', str(params), '-c', '/controller_manager'], stdout=log, stderr=subprocess.STDOUT, timeout=120)
        if spawner.returncode != 0:
            raise RuntimeError('the spawner failed; see the launch log')
        states = runner.controllers()
        if any(states.get(c) != 'active' for c in ESTIMATORS):
            raise RuntimeError(f'estimators not active: {states}')

        bag = subprocess.Popen(
            ['ros2', 'bag', 'record', '-s', 'mcap', '-o', str(out / 'bag'), JOINT_STATES, GROUND_TRUTH,
             WRENCH_COMMAND, *LIVE.values()], start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        # The bag may take seconds to subscribe; record 2 s before the scenario starts, whatever that takes.
        runner.wait_for(lambda: all(runner.node.count_subscribers(topic) > 0 for topic in
                                    [JOINT_STATES, GROUND_TRUTH, *LIVE.values()]), 'the bag subscriptions', launch,
                        timeout=60.0)
        runner.spin(2.0)

        t0 = runner.now() + 0.2
        end = max(wrench.end, 8.0 if np.any(motion.amplitude) else 0.0) + 1.0
        last_target = -1.0
        last_wrench = -1.0
        while True:
            rclpy.spin_once(runner.node, timeout_sec=0.0005)
            t = runner.now() - t0
            if t >= end:
                break
            if t - last_wrench >= 0.001:
                runner.publish_wrench(wrench(t) if t >= 0.0 else np.zeros(6))
                last_wrench = t
            if t - last_target >= TARGET_DT:
                runner.publish_target(motion, t0, max(t, 0.0))
                last_target = t
            if launch.poll() is not None:
                raise RuntimeError('the launch exited during the scenario')
        runner.publish_wrench(np.zeros(6))
        runner.spin(0.5)
        stop(bag)
        bag = None
        counts = bag_to_csv(out / 'bag', out)
        (out / 'scenario.json').write_text(json.dumps(dict(
            name=name, motion=motion.name, wrench=wrench.name, t0=t0, duration=end,
            motion_description=motion.description, wrench_description=wrench.description,
            events=wrench.events, estimators=ESTIMATORS, samples=counts), indent=1))
        shutil.rmtree(out / 'bag')
        print(f'{name}: {counts}', flush=True)
    finally:
        stop(bag)
        stop(launch)
        log.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--scenarios', nargs='*', default=list(scenarios.SCENARIOS))
    parser.add_argument('--data', type=Path, default=HERE / 'data')
    args = parser.parse_args()
    args.data.mkdir(parents=True, exist_ok=True)
    params = write_params(args.data)

    rclpy.init()
    node = rclpy.create_node('ur5_force_estimator_benchmark',
                             parameter_overrides=[Parameter('use_sim_time', value=True)])
    runner = Runner(node)
    failed = []
    for name in args.scenarios:
        try:
            run(runner, name, args.data, params)
        except Exception as error:  # keep going with the other scenarios
            print(f'{name}: FAILED: {error}', flush=True)
            failed.append(name)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
