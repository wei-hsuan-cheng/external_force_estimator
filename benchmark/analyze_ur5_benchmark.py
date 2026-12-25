#!/usr/bin/env python3
"""Replay, score and plot the UR5 benchmark recorded by run_ur5_benchmark.py.

Every estimator is replayed (external_force_estimator_replay) on the recorded 1 kHz joint samples of each scenario,
as recorded (clean: MuJoCo states have no noise) and with an assumed sensor noise, with the parameter file the
controllers ran with. The clean replay is checked against the live controller output. Then the metrics of the
comparison protocol, of the wrench (6-D) and of the external joint torque (one per joint), and the figures. Writes <out>/metrics.json, <out>/results.md, <out>/*.png.

  source <workspace>/install/setup.bash
  python3 analyze_ur5_benchmark.py [--data benchmark/data] [--out benchmark/results]
"""
import argparse
import copy
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pinocchio as pin  # noqa: E402
import yaml  # noqa: E402
from ament_index_python.packages import get_package_prefix  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import scenarios  # noqa: E402

HERE = Path(__file__).resolve().parent
REPLAY = Path(get_package_prefix('external_force_estimator')) / 'lib' / 'external_force_estimator' / \
    'external_force_estimator_replay'

# controller in ur5_estimators.yaml, estimator, label, color (categorical slots 1-4 of the reference palette)
ESTIMATORS = [
    ('bench_momentum_observer', 'momentum_observer', 'Momentum observer', '#257de0'),
    ('bench_momentum_dkf', 'momentum_dkf', 'Momentum DKF', '#f47230'),
    ('bench_momentum_wrench_kf', 'momentum_wrench_kf', 'Momentum wrench KF', '#00b894'),
    ('bench_momentum_wrench_imm', 'momentum_wrench_kf', 'Momentum wrench KF, IMM', '#f2a600'),
    ('bench_momentum_wrench_imm_ramp', 'momentum_wrench_kf', 'Momentum wrench KF, IMM + ramp', '#ee7fac'),
]
OBSERVER = ESTIMATORS[0][0]
TRUTH_COLOR = '#666666'
TEXT = '#191919'
GRID = '#e6e6e6'

# Assumed sensor noise of the noisy replay, white, per sample at 1 kHz.
NOISE = {'position': 1.0e-5, 'velocity': 0.01, 'effort': 0.2}  # [rad], [rad/s], [N m]
H = 1.0e-3
BANDWIDTHS = [25.0, 50.0, 100.0, 200.0, 400.0]  # [rad/s] of the sweep
CALIBRATED_SD = [0.01, 0.1, 1.0, 10.0, 100.0, 1000.0]  # S_d of the noise-model DKF sweep
# Wrench KF at 100 rad/s: the DKF's S_d = 0.1 mapped to the wrench at the home pose, S_d (J J^T)^-1, averaged over the
# force and the torque axes [N^2/s, (N m)^2/s].
WRENCH_KF_100 = (1.25, 0.13)
FORCE = slice(0, 3)
TORQUE = slice(3, 6)
# A wrench component counts as without a wrench once its truth has been zero this long [s]: its error then is a
# transient on another axis, or a false reading, and not the lag of its own step.
QUIET_WINDOW = 0.2
# Model errors of the robustness replay: the estimators' friction (fc, fv) and armature times these factors.
MODEL_ERRORS = {'friction and armature x0.5': 0.5, 'friction and armature x1.5': 1.5}
ROBUST_SCENARIOS = ['hold_steps', 'slow_steps', 'fast_sines', 'fast_free', 'reversal_free']
RELATIVE_ERROR_THRESHOLD = 0.3  # relativeProjectionErrorThreshold of the observer and the DKF


# ------------------------------------------------------------------------------------------------ data and replay

def load_csv(path):
    with open(path) as f:
        header = f.readline().strip().split(',')
    data = np.loadtxt(path, delimiter=',', skiprows=1, ndmin=2)
    return header, data


def wrench_columns(header, data, prefix=''):
    names = ['force.x', 'force.y', 'force.z', 'torque.x', 'torque.y', 'torque.z']
    return np.column_stack([data[:, header.index(prefix + n)] for n in names])


class Scenario:
    """A recorded scenario. Times are relative to its start; wrenches are rotated into the world axes."""

    def __init__(self, directory, urdf):
        self.dir = directory
        self.meta = json.loads((directory / 'scenario.json').read_text())
        self.name = self.meta['name']
        self.t0 = self.meta['t0']
        self.end = self.meta['duration']
        self.motion, self.wrench = scenarios.scenario(self.name)
        _, gt = load_csv(directory / 'ground_truth.csv')
        # MuJoCo reports the wrench it applied on a wall-clock timer, stamped with the sim time: some sim steps
        # repeat, some are missing. One value per stamp (the last one).
        stamps, last = np.unique(gt[::-1, 0], return_index=True)
        self.truth_t = stamps - self.t0
        self.truth = gt[::-1][last, 1:7]
        # The tool0 orientation at every joint sample, by forward kinematics.
        header, joints = load_csv(directory / 'joint_states.csv')
        model = pin.buildModelFromUrdf(str(urdf))
        data = model.createData()
        tool = model.getFrameId('ur_arm_tool0')
        columns = [header.index(f'{model.names[j]}.position') for j in range(1, model.njoints)]
        velocities = [header.index(f'{model.names[j]}.velocity') for j in range(1, model.njoints)]
        self.joint_t = joints[:, 0] - self.t0
        self.joint_speed = np.linalg.norm(joints[:, velocities], axis=1)  # [rad/s]
        self.joint_names = [model.names[j] for j in range(1, model.njoints)]
        self.rotations = np.empty((len(joints), 3, 3))
        self.J = np.empty((len(joints), 6, len(columns)))  # tool0 Jacobians, world axes (LOCAL_WORLD_ALIGNED)
        for i, row in enumerate(joints):
            pin.framesForwardKinematics(model, data, row[columns])
            self.rotations[i] = data.oMf[tool].rotation
            self.J[i] = pin.computeFrameJacobian(model, data, row[columns], tool, pin.LOCAL_WORLD_ALIGNED)
        # The applied wrench trails the command by the transport of the command message: the lag that matches the
        # reported samples best. Between the reported samples, the truth is the command delayed by it.
        reported = self.world(self.truth_t, self.truth)
        errors = [np.mean(np.abs(self.command(self.truth_t - 1.0e-3 * k) - reported)) for k in range(6)]
        self.lag = 1.0e-3 * int(np.argmin(errors))
        self.lag_match = float(np.mean(np.all(np.abs(self.command(self.truth_t - self.lag) - reported) < 1.0e-6,
                                              axis=1)))

    def command(self, t):
        """The commanded wrench at times t, world axes."""
        return np.array([self.wrench(x) for x in t]).reshape(len(t), 6)

    def world(self, t, w):
        """Tool0-axes wrenches at times t in the world axes."""
        R = self.rotations[np.clip(np.searchsorted(self.joint_t, t - 1.0e-7), 0, len(self.joint_t) - 1)]
        return np.concatenate([np.einsum('nij,nj->ni', R, w[:, FORCE]), np.einsum('nij,nj->ni', R, w[:, TORQUE])],
                              axis=1)

    def truth_at(self, t):
        """The applied wrench at times t, world axes: as MuJoCo reported it, else the command delayed by the lag."""
        i = np.clip(np.searchsorted(self.truth_t, t - 1.0e-7), 0, len(self.truth_t) - 1)
        reported = np.abs(self.truth_t[i] - t) < 1.0e-7
        w = self.command(t - self.lag)
        w[reported] = self.world(t[reported], self.truth[i[reported]])
        return w

    def jacobian_at(self, t):
        return self.J[np.clip(np.searchsorted(self.joint_t, np.asarray(t) - 1.0e-7), 0, len(self.joint_t) - 1)]

    def torque_truth_at(self, t, joints):
        """The external joint torque of the applied wrench, J(q)^T W, at times t, columns in the order of joints."""
        tau = np.einsum('nij,ni->nj', self.jacobian_at(t), self.truth_at(t))
        return tau[:, [self.joint_names.index(j) for j in joints]]

    def estimate(self, run):
        """Times and world-axes wrench of a replayed or live estimate."""
        t = run['t'] - self.t0
        return t, self.world(t, run['wrench'])

    def live(self, controller):
        _, data = load_csv(self.dir / f'live_{controller}.csv')
        t = data[:, 0] - self.t0
        return t, self.world(t, data[:, 1:7])


def fill_gaps(src, dst):
    """Puts back the joint samples the realtime publisher of the joint state broadcaster dropped, so the replay steps
    like the live controllers did: a replay over the longer step would differ from them (most for the momentum
    observer, whose discrete update rings for K dt near 2). Every recorded stamp stays; an interval of m control
    periods gets m - 1 evenly spaced samples, filled by linear interpolation. Returns how many were filled."""
    header, data = load_csv(src)
    t = data[:, 0]
    steps = np.maximum(1, np.round(np.diff(t) / H)).astype(int)
    times = np.concatenate([t[i] + np.arange(m) * (t[i + 1] - t[i]) / m for i, m in enumerate(steps)] + [t[-1:]])
    filled = np.column_stack([times] + [np.interp(times, t, data[:, i]) for i in range(1, data.shape[1])])
    np.savetxt(dst, filled, delimiter=',', header=','.join(header), comments='', fmt='%.17g')
    return int(len(times) - len(t))


def add_noise(src, dst, seed):
    header, data = load_csv(src)
    rng = np.random.default_rng(seed)
    noisy = data.copy()
    for i, name in enumerate(header):
        kind = name.rsplit('.', 1)[-1]
        if kind in NOISE:
            noisy[:, i] += rng.normal(0.0, NOISE[kind], len(noisy))
    np.savetxt(dst, noisy, delimiter=',', header=','.join(header), comments='', fmt='%.17g')


def run_replay(command, timeout=900.0, attempts=2):
    """Runs external_force_estimator_replay. It creates a ROS node only to read the parameter file, so DDS discovery
    is off; a replay that still hangs in DDS (seen once in a few thousand runs) is killed and run again."""
    env = dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE='OFF')
    for attempt in range(attempts):
        try:
            subprocess.run(command, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env,
                           timeout=timeout)
            return
        except subprocess.TimeoutExpired:
            if attempt == attempts - 1:
                raise


def replay(params, samples, prefix, controllers):
    command = [str(REPLAY), '--params', str(params), '--input', str(samples), '--output-prefix', str(prefix)]
    for controller, estimator in controllers:
        command += ['--estimator', f'{controller}:{estimator}']
    run_replay(command)
    out = {}
    for controller, _ in controllers:
        header, data = load_csv(f'{prefix}_{controller}.csv')
        joints = [h[len('external_torque.'):] for h in header if h.startswith('external_torque.')]
        out[controller] = dict(header=header, t=data[:, 0], update_us=data[:, 1], wrench=wrench_columns(
            header, data, 'wrench.'), valid=data[:, header.index('valid')], joints=joints,
            torque=np.column_stack([data[:, header.index(f'external_torque.{j}')] for j in joints]),
            relative_error=data[:, header.index('diagnostics.relative_projection_error')])
        for model in ('step', 'ramp'):
            if f'diagnostics.{model}_probability' in header:
                out[controller][f'{model}_probability'] = data[:, header.index(f'diagnostics.{model}_probability')]
        if 'wrench_std.force.x' in header:
            out[controller]['wrench_std'] = np.column_stack(
                [data[:, header.index('wrench_std.' + n)] for n in
                 ['force.x', 'force.y', 'force.z', 'torque.x', 'torque.y', 'torque.z']])
    return out


def sweep_params(base_params, path):
    """The bandwidth families at the matched settings (no momentum process noise, no velocity noise, the 1e-3 momentum
    noise floor, a 100 Hz velocity filter), whatever the tuning of ur5_estimators.yaml."""
    base = yaml.safe_load(Path(base_params).read_text())
    gmo = base['bench_momentum_observer']['ros__parameters']
    n = len(gmo['jointNames'])
    matched = dict(velocityFilterCutoffHz=100.0, momentumProcessNoise=[0.0] * n, velocityStdDev=[0.0] * n,
                   momentumMeasurementStdDev=[1.0e-3] * n)
    gmo = dict(gmo, velocityFilterCutoffHz=100.0)
    dkf = dict(base['bench_momentum_dkf']['ros__parameters'], **matched)
    wkf = dict(base['bench_momentum_wrench_kf']['ros__parameters'], **matched)
    params, families = {}, {'Momentum observer': [], 'Momentum DKF': [], 'Momentum DKF, noise model': [],
                            'Momentum wrench KF': []}
    for w in BANDWIDTHS:
        name = f'sweep_gmo_{w:g}'
        params[name] = {'ros__parameters': dict(copy.deepcopy(gmo), observerGains=[w] * 6)}
        families['Momentum observer'].append((name, 'momentum_observer', w))
        name = f'sweep_dkf_{w:g}'
        sd = w ** 4 * 1.0e-6 * H
        params[name] = {'ros__parameters': dict(copy.deepcopy(dkf), disturbanceProcessNoise=[sd] * 6)}
        families['Momentum DKF'].append((name, 'momentum_dkf', w))
        name = f'sweep_wkf_{w:g}'
        scale = (w / 100.0) ** 4
        params[name] = {'ros__parameters': dict(copy.deepcopy(wkf), forceProcessNoise=WRENCH_KF_100[0] * scale,
                                                torqueProcessNoise=WRENCH_KF_100[1] * scale)}
        families['Momentum wrench KF'].append((name, 'momentum_wrench_kf', w))
    for sd in CALIBRATED_SD:
        name = 'sweep_dkfn_' + f'{sd:g}'.replace('.', 'p')
        params[name] = {'ros__parameters': dict(
            copy.deepcopy(dkf), disturbanceProcessNoise=[sd] * 6, velocityStdDev=[NOISE['velocity']] * 6,
            momentumProcessNoise=[NOISE['effort'] ** 2 * H] * 6, momentumMeasurementStdDev=[1.0e-6] * 6)}
        families['Momentum DKF, noise model'].append((name, 'momentum_dkf', sd))
    Path(path).write_text(yaml.safe_dump(params, sort_keys=False))
    return families


# ------------------------------------------------------------------------------------------------------- metrics

def model_error_params(base_params, path, factor):
    """The estimators of ur5_estimators.yaml with their friction (fc, fv) and armature times factor."""
    base = yaml.safe_load(Path(base_params).read_text())
    params = {}
    for c, _, _, _ in ESTIMATORS:
        p = base[c]['ros__parameters']
        p['armature'] = [factor * a for a in p['armature']]
        for key in ('fc', 'fv'):
            p['jointFriction'][key] = [factor * a for a in p['jointFriction'][key]]
        params[c] = base[c]
    Path(path).write_text(yaml.safe_dump(params, sort_keys=False))


def rms(x):
    return float(np.sqrt(np.mean(np.sum(np.square(x), axis=1)))) if len(x) else float('nan')


def r2(estimate, truth):
    total = np.sum((truth - truth.mean()) ** 2)
    return float(1.0 - np.sum((estimate - truth) ** 2) / total) if total > 0 else float('nan')


def consistency(s, t, w, tau, joints):
    """||tau_MO - J^T W|| / ||tau_MO|| of a wrench W (world axes) against the observer's joint torque tau."""
    J = s.jacobian_at(t)[:, :, [s.joint_names.index(j) for j in joints]]
    explained = np.einsum('nij,ni->nj', J, w)
    return np.linalg.norm(tau - explained, axis=1) / np.maximum(np.linalg.norm(tau, axis=1), 1.0e-9)


def quiet(t, truth):
    """Per sample and component: the truth has been zero for QUIET_WINDOW."""
    zero = np.abs(truth) < 1.0e-9
    index = np.arange(len(t))[:, None]
    last = np.maximum.accumulate(np.where(zero, -1, index), axis=0)  # last sample with a wrench, -1 if none
    since = np.where(last >= 0, t[:, None] - t[np.maximum(last, 0)], np.inf)
    return zero & (since >= QUIET_WINDOW)


def off_axis_peaks(t, err, truth):
    """The largest force and torque error on the components without a wrench (quiet()): what a contact threshold
    must exceed to raise no false alarm."""
    e = np.where(quiet(t, truth), err, 0.0)
    return (float(np.linalg.norm(e[:, FORCE], axis=1).max()) if len(e) else float('nan'),
            float(np.linalg.norm(e[:, TORQUE], axis=1).max()) if len(e) else float('nan'))


def projected(s, w, reference_time, part):
    """The estimate along the commanded wrench direction of an event, over its amplitude: 1 when exact."""
    reference = s.wrench(reference_time)[part]
    amplitude = np.linalg.norm(reference)
    return w[:, part] @ (reference / amplitude) / amplitude, amplitude


def step_metrics(s, t, w):
    out = []
    for start, end, label in s.wrench.events:
        part = TORQUE if 'N m' in label else FORCE
        m = (t >= start - 0.05) & (t < end)
        y, _ = projected(s, w[m], 0.5 * (start + end), part)
        tt = t[m] - start - s.lag  # from the applied onset
        after = tt >= 0.0
        t10 = tt[after][np.argmax(y[after] >= 0.1)] if (y[after] >= 0.1).any() else float('nan')
        t90 = tt[after][np.argmax(y[after] >= 0.9)] if (y[after] >= 0.9).any() else float('nan')
        window = after & (tt < 0.3)
        tail = (t >= end - 0.5) & (t < end)
        err = w[tail][:, part] - s.truth_at(t[tail])[:, part]
        out.append(dict(event=label, rise_ms=1e3 * (t90 - t10), delay_10_ms=1e3 * t10,
                        overshoot_pct=100.0 * (y[window].max() - 1.0),
                        steady_error=float(np.linalg.norm(err.mean(axis=0)))))
    return out


def sine_metrics(s, t, w):
    out = []
    for start, end, label in s.wrench.events:
        f = float(label.split()[0])
        begin = start + max(0.25, 1.0 / f)
        m = (t >= begin) & (t < end)
        y, _ = projected(s, w[m], start + 0.25 / f, FORCE)
        truth, _ = projected(s, s.truth_at(t[m]), start + 0.25 / f, FORCE)
        basis = np.column_stack([np.sin(2 * math.pi * f * t[m]), np.cos(2 * math.pi * f * t[m]), np.ones(m.sum())])
        a = np.linalg.lstsq(basis, y, rcond=None)[0]
        b = np.linalg.lstsq(basis, truth, rcond=None)[0]
        ratio = math.hypot(a[0], a[1]) / math.hypot(b[0], b[1])
        phase = math.degrees(math.atan2(a[1], a[0]) - math.atan2(b[1], b[0]))
        phase = (phase + 180.0) % 360.0 - 180.0
        out.append(dict(frequency_hz=f, amplitude_ratio=ratio, phase_deg=phase))
    return out


def pulse_metrics(s, t, w, threshold=5.0):
    out = []
    for start, end, label in s.wrench.events:
        m = (t >= start) & (t < end + 0.2)
        magnitude = np.linalg.norm(w[m][:, FORCE], axis=1)
        hit = magnitude >= threshold
        onset = start + s.lag
        out.append(dict(event=label, detection_ms=1e3 * (t[m][np.argmax(hit)] - onset) if hit.any() else float('nan'),
                        peak_ratio=float(magnitude.max() / 30.0)))
    return out


def free_metrics(t, w, begin):
    m = t >= begin
    magnitude = np.linalg.norm(w[m][:, FORCE], axis=1)
    return dict(force_rms=float(np.sqrt(np.mean(magnitude ** 2))), force_p95=float(np.percentile(magnitude, 95)),
                force_max=float(magnitude.max()),
                torque_rms=float(np.sqrt(np.mean(np.sum(w[m][:, TORQUE] ** 2, axis=1)))))


def rest_metrics(t, w):
    m = (t >= 0.5) & (t < 3.5)
    f = w[m][:, FORCE]
    return dict(force_bias=float(np.linalg.norm(f.mean(axis=0))), force_noise=float(np.sqrt(np.trace(np.cov(f.T)))),
                torque_noise=float(np.sqrt(np.trace(np.cov(w[m][:, TORQUE].T)))))


def score(s, run, observer=None):
    """The metrics of one estimate; with the observer's replay of the same samples, also the fraction of samples
    whose wrench passes the observer's projection check against the observer's joint torque."""
    t, w = s.estimate(run)
    m = (t >= 0.0) & (t < s.end)
    t, w, tau, valid = t[m], w[m], run['torque'][m], run['valid'][m] > 0.5
    truth = s.truth_at(t)
    err = w - truth
    tau_truth = s.torque_truth_at(t, run['joints'])
    tau_err = tau - tau_truth
    force_peak, torque_peak = off_axis_peaks(t, err, truth)
    out = dict(force_rmse=rms(err[:, FORCE]), torque_rmse=rms(err[:, TORQUE]), off_axis_force_peak=force_peak,
               off_axis_torque_peak=torque_peak, valid_fraction=float(valid.mean()),
               force_rmse_valid=rms(err[valid][:, FORCE]), torque_rmse_valid=rms(err[valid][:, TORQUE]),
               joint_torque_rmse=rms(tau_err),
               joint_rmse=[float(np.sqrt(np.mean(tau_err[:, j] ** 2))) for j in range(tau.shape[1])])
    if observer is not None:
        om = (observer['t'] - s.t0 >= 0.0) & (observer['t'] - s.t0 < s.end)
        if om.sum() == m.sum():
            e = consistency(s, t, w, observer['torque'][om], observer['joints'])
            out['consistent_fraction'] = float(np.mean(e <= RELATIVE_ERROR_THRESHOLD))
    if s.wrench.name == 'arbitrary':
        out['r2'] = [r2(w[:, k], truth[:, k]) for k in range(6)]
        out['joint_r2'] = [r2(tau[:, j], tau_truth[:, j]) for j in range(tau.shape[1])]
    if s.wrench.name in ('steps', 'ramp'):
        out['steps'] = step_metrics(s, t, w) if s.wrench.name == 'steps' else []
    if s.wrench.name == 'sines':
        out['sines'] = sine_metrics(s, t, w)
    if s.wrench.name == 'pulses':
        out['pulses'] = pulse_metrics(s, t, w)
    if s.wrench.name == 'none':
        out['free'] = free_metrics(t, w, scenarios.MOTION_START + scenarios.MOTION_RAMP)
    if s.motion.name == 'hold':
        out['rest'] = rest_metrics(t, w)
    return out


# ------------------------------------------------------------------------------------------------------- figures

def style(ax, ylabel=None, xlabel=None):
    ax.spines[['top', 'right']].set_visible(False)
    ax.spines[['left', 'bottom']].set_color('#999999')
    ax.tick_params(colors=TEXT, labelsize=8)
    ax.grid(True, color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)
    if ylabel:
        ax.set_ylabel(ylabel, color=TEXT, fontsize=9)
    if xlabel:
        ax.set_xlabel(xlabel, color=TEXT, fontsize=9)


def plot_series(ax, s, runs, part_index, window, label_truth=True):
    t_grid, _ = s.estimate(runs[ESTIMATORS[0][0]])  # the sample times, where MuJoCo reported the applied wrench
    t_grid = t_grid[(t_grid >= window[0]) & (t_grid < window[1])]
    ax.plot(t_grid, s.truth_at(t_grid)[:, part_index], color=TRUTH_COLOR, lw=2.2, label='Applied (MuJoCo)' if
            label_truth else None, solid_capstyle='round')
    for controller, _, label, color in ESTIMATORS:
        t, w = s.estimate(runs[controller])
        m = (t >= window[0]) & (t < window[1])
        y = w[m][:, part_index].copy()
        y[runs[controller]['valid'][m] <= 0.5] = np.nan  # invalid samples are not published: gaps
        ax.plot(t[m], y, color=color, lw=1.3, label=label)


AXIS = ['$f_x$', '$f_y$', '$f_z$', '$\\tau_x$', '$\\tau_y$', '$\\tau_z$']


def figure_steps(s, runs, path):
    fig, axes = plt.subplots(4, 2, figsize=(11, 9), gridspec_kw=dict(width_ratios=[3, 1.2]))
    for row, ((start, end, label), k) in enumerate(zip(s.wrench.events, [0, 1, 2, 5])):
        plot_series(axes[row, 0], s, runs, k, (3.0, 16.0), label_truth=row == 0)
        style(axes[row, 0], f'{AXIS[k]} [{"N m" if k >= 3 else "N"}]', 'time [s]' if row == 3 else None)
        plot_series(axes[row, 1], s, runs, k, (start - 0.02, start + 0.10), label_truth=False)
        style(axes[row, 1], None, 'time [s]' if row == 3 else None)
        axes[row, 1].set_title(f'{label}: onset', fontsize=8, color=TEXT)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, fontsize=8, ncol=len(handles), loc='upper center',
               bbox_to_anchor=(0.5, 0.955), columnspacing=1.2, handlelength=1.6)
    fig.suptitle('Holding the home pose, wrench steps at the tool (world axes)', fontsize=11, color=TEXT)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(path, dpi=150)
    plt.close(fig)


def figure_ramp_pulses(ramp, ramp_runs, pulses, pulse_runs, path):
    fig, axes = plt.subplots(2, 2, figsize=(11, 6), gridspec_kw=dict(width_ratios=[2, 1.4]))
    for k, ax in zip([0, 2], axes[:, 0]):
        plot_series(ax, ramp, ramp_runs, k, (3.0, 13.0), label_truth=k == 0)
        style(ax, f'{AXIS[k]} [N]', 'time [s]' if k == 2 else None)
    axes[0, 0].set_title('Ramp to 25 N and back', fontsize=9, color=TEXT)
    axes[0, 0].legend(frameon=False, fontsize=8, loc='lower center')
    for ax, (start, width) in zip(axes[:, 1], [scenarios.PULSES[0], scenarios.PULSES[2]]):
        plot_series(ax, pulses, pulse_runs, 0, (start - 0.03, start + width + 0.12), label_truth=False)
        style(ax, '$f_x$ [N]', 'time [s]')
        ax.set_title(f'{30:g} N impact for {1000 * width:.0f} ms', fontsize=9, color=TEXT)
    fig.suptitle('Holding the home pose: ramp and impacts at the tool (world axes)', fontsize=11, color=TEXT)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def figure_sines(s, runs, metrics, path):
    fig = plt.figure(figsize=(11, 6.5))
    grid = fig.add_gridspec(2, 4, height_ratios=[1, 1.1])
    for i, (start, end, label) in enumerate(s.wrench.events):
        ax = fig.add_subplot(grid[0, i])
        f = float(label.split()[0])
        plot_series(ax, s, runs, 0, (end - min(2.0 / f, 1.0), end), label_truth=i == 0)
        style(ax, '$f_x$ [N]' if i == 0 else None, 'time [s]')
        ax.set_title(label, fontsize=9, color=TEXT)
    handles, labels = fig.axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, fontsize=8, ncol=len(handles), loc='upper center',
               bbox_to_anchor=(0.5, 0.955), columnspacing=1.2, handlelength=1.6)
    frequencies = np.logspace(math.log10(0.3), math.log10(15.0), 200)
    w = 2 * math.pi * frequencies
    amp, phase = fig.add_subplot(grid[1, :2]), fig.add_subplot(grid[1, 2:])
    k = 100.0
    amp.plot(frequencies, k / np.sqrt(w ** 2 + k ** 2), color='#bbbbbb', lw=1.0, ls='--',
             label='first order, 100 rad/s')
    phase.plot(frequencies, -np.degrees(np.arctan2(w, k)), color='#bbbbbb', lw=1.0, ls='--')
    amp.plot(frequencies, 1.0 / np.sqrt(1.0 + (w / k) ** 4), color='#bbbbbb', lw=1.0, ls=':',
             label='Butterworth, 100 rad/s')
    phase.plot(frequencies, -np.degrees(np.arctan2(math.sqrt(2) * w * k, k * k - w * w)), color='#bbbbbb', lw=1.0,
               ls=':')
    for controller, _, label, color in ESTIMATORS:
        rows = metrics[controller]['sines']
        f = [r['frequency_hz'] for r in rows]
        amp.plot(f, [r['amplitude_ratio'] for r in rows], 'o-', color=color, lw=1.3, ms=6, label=label)
        phase.plot(f, [r['phase_deg'] for r in rows], 'o-', color=color, lw=1.3, ms=6)
    for ax, ylabel in [(amp, 'amplitude ratio'), (phase, 'phase [deg]')]:
        ax.set_xscale('log')
        style(ax, ylabel, 'frequency [Hz]')
    amp.legend(frameon=False, fontsize=8, loc='lower left')
    fig.suptitle('10 N sinusoidal force at the tool while holding: tracking and frequency response', fontsize=11,
                 color=TEXT)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(path, dpi=150)
    plt.close(fig)


def figure_motion(rows, path, title):
    """rows: (scenario, runs, window, components); a component None plots the force magnitude."""
    panels = [(s, runs, window, k, j == 0) for s, runs, window, components in rows for j, k in enumerate(components)]
    fig, axes = plt.subplots(len(panels), 1, figsize=(11, 2.1 * len(panels) + 0.7), squeeze=False)
    for ax, (s, runs, window, k, first) in zip(axes[:, 0], panels):
        xlabel = 'time [s]' if ax is axes[-1, 0] else None
        if k is None:
            for controller, _, label, color in ESTIMATORS:
                t, w = s.estimate(runs[controller])
                m = (t >= window[0]) & (t < window[1])
                ax.plot(t[m], np.linalg.norm(w[m][:, FORCE], axis=1), color=color, lw=1.2, label=label)
            style(ax, '|f| [N]', xlabel)
        else:
            plot_series(ax, s, runs, k, window)
            style(ax, f'{AXIS[k]} [{"N m" if k >= 3 else "N"}]', xlabel)
        if first:
            ax.set_title(f'{s.name}: {s.motion.description}; {s.wrench.description}', fontsize=8.5, color=TEXT,
                         loc='left')
    height = fig.get_figheight()  # the legend in a row of its own between the title and the panels
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, fontsize=8, ncol=len(handles), loc='upper center',
               bbox_to_anchor=(0.5, 1.0 - 0.4 / height), columnspacing=1.2, handlelength=1.6)
    fig.suptitle(title, fontsize=11, color=TEXT, y=1.0 - 0.12 / height)
    fig.tight_layout(rect=(0, 0, 1, 1.0 - 0.65 / height))
    fig.savefig(path, dpi=150)
    plt.close(fig)


def legend_row(fig, ax, height):
    handles, labels = ax.get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, fontsize=8, ncol=len(handles), loc='upper center',
               bbox_to_anchor=(0.5, 1.0 - 0.38 / height), columnspacing=1.2, handlelength=1.6)


def figure_joint_torque(s, runs, metrics, path):
    """The external torque of every joint against J^T W of the applied wrench."""
    joints = runs[OBSERVER]['joints']
    fig, axes = plt.subplots(len(joints), 1, figsize=(11, 1.6 * len(joints) + 1.2), sharex=True)
    for j, ax in enumerate(axes):
        t, _ = s.estimate(runs[OBSERVER])
        m = (t >= 0.0) & (t < s.end)
        ax.plot(t[m], s.torque_truth_at(t[m], joints)[:, j], color=TRUTH_COLOR, lw=2.0,
                label='$J^T W$ applied' if j == 0 else None)
        for controller, _, label, color in ESTIMATORS:
            tc, _ = s.estimate(runs[controller])
            mc = (tc >= 0.0) & (tc < s.end)
            ax.plot(tc[mc], runs[controller]['torque'][mc, j], color=color, lw=1.0, label=label)
        style(ax, f'{joints[j].replace("ur_arm_", "").replace("_joint", "")} [N m]',
              'time [s]' if j == len(joints) - 1 else None)
        text = '  '.join(f'{metrics[c]["joint_rmse"][j]:.3f}' for c, _, _, _ in ESTIMATORS)
        ax.text(0.995, 0.97, f'RMSE [N m]: {text}', transform=ax.transAxes, ha='right', va='top', fontsize=7,
                color=TEXT)
    height = fig.get_figheight()
    legend_row(fig, axes[0], height)
    fig.suptitle(f'{s.name}: external joint torque (the wrench filters report $J^T \\hat W$)', fontsize=10,
                 color=TEXT, y=1.0 - 0.1 / height)
    fig.tight_layout(rect=(0, 0, 1, 1.0 - 0.7 / height))
    fig.savefig(path, dpi=130)
    plt.close(fig)


def figure_arbitrary(s, runs, metrics, path):
    """The arbitrary wrench: every component over time, and the R^2 of each estimator."""
    fig, axes = plt.subplots(6, 2, figsize=(14, 12.5), gridspec_kw=dict(width_ratios=[4.2, 1]))
    for k in range(6):
        plot_series(axes[k, 0], s, runs, k, (0.0, s.end), label_truth=k == 0)
        style(axes[k, 0], f'{AXIS[k]} [{"N m" if k >= 3 else "N"}]', 'time [s]' if k == 5 else None)
        bar = axes[k, 1]
        values = [metrics[c]['r2'][k] for c, _, _, _ in ESTIMATORS]
        bar.barh(range(len(ESTIMATORS)), np.clip(values, -1.0, 1.0), color=[c for _, _, _, c in ESTIMATORS])
        for i, v in enumerate(values):
            bar.text(max(min(v, 1.0), 0.0) + 0.02, i, f'{v:.2f}', va='center', fontsize=7, color=TEXT)
        bar.set_xlim(-1.0, 1.25)
        bar.set_yticks([])
        bar.axvline(0.0, color='#999999', lw=0.6)
        style(bar, None, '$R^2$' if k == 5 else None)
    height = fig.get_figheight()
    legend_row(fig, axes[0, 0], height)
    fig.suptitle(f'{s.name}: {s.motion.description}; {s.wrench.description}\nwrench at the tool, world axes '
                 '(invalid samples are gaps); right: $R^2$ of each estimator', fontsize=10, color=TEXT,
                 y=1.0 - 0.08 / height)
    fig.tight_layout(rect=(0, 0, 1, 1.0 - 0.6 / height))
    fig.savefig(path, dpi=130)
    plt.close(fig)


# A family's colour is its estimator's; a variant of an estimator is dashed with open markers.
SWEEP_STYLE = {
    'Momentum observer': dict(color=ESTIMATORS[0][3], ls='-', offset=(4, 6), ha='left'),
    'Momentum DKF': dict(color=ESTIMATORS[1][3], ls='-', offset=(-6, -11), ha='right'),
    'Momentum DKF, noise model': dict(color=ESTIMATORS[1][3], ls='--', mfc='white', offset=(12, -3), ha='left',
                                      moved={'S_d 1': ((0, -14), 'center'), 'S_d 0.1': ((0, 8), 'center')}),
    'Momentum wrench KF': dict(color=ESTIMATORS[2][3], ls='-', offset=(-7, 5), ha='right',
                               moved={'25 rad/s': ((0, 7), 'center')}),  # labels moved clear of the tuned stars
}
TUNED_LABEL = {  # label, offset [points], alignment of the tuned estimators on the trade-off plot
    'Momentum observer': ('observer, tuned', (8, 6), 'left'),
    'Momentum DKF': ('DKF, tuned', (10, -10), 'left'),
    'Momentum wrench KF': ('wrench KF, tuned', (-10, -12), 'right'),
    'Momentum wrench KF, IMM': ('wrench KF IMM, tuned', (9, 3), 'left'),
    'Momentum wrench KF, IMM + ramp': ('IMM + ramp, tuned (inner star)', (9, -12), 'left'),
}


def figure_tradeoff(sweep, tuned, path):
    fig, ax = plt.subplots(figsize=(9, 6))
    for family, points in sweep.items():
        st = SWEEP_STYLE[family]
        x = [p['rise_ms'] for p in points]
        y = [p['force_noise'] for p in points]
        ax.plot(x, y, marker='o', ls=st['ls'], color=st['color'], mfc=st.get('mfc', st['color']), mew=1.4, lw=1.4,
                ms=6, label=family)
        for p in points:
            offset, ha = st.get('moved', {}).get(p['label'], (st['offset'], st['ha']))
            ax.annotate(p['label'], (p['rise_ms'], p['force_noise']), textcoords='offset points', xytext=offset,
                        ha=ha, fontsize=7, color=TEXT)
    drawn = []
    for (_, _, label, color), point in zip(ESTIMATORS, tuned):
        xy = np.array([point['rise_ms'], point['force_noise']])
        inner = any(np.all(np.abs(np.log(xy / other)) < 0.1) for other in drawn)  # smaller on a star it would hide
        drawn.append(xy)
        ax.plot(*xy, marker='*', ms=8 if inner else 15, color=color, mec='none' if inner else 'white', mew=1.0, ls='',
                zorder=6 if inner else 5)
        text, offset, ha = TUNED_LABEL[label]
        ax.annotate(text, (point['rise_ms'], point['force_noise']), textcoords='offset points', xytext=offset, ha=ha,
                    fontsize=7, color=TEXT)
    ax.plot([], [], marker='*', ms=12, color=TRUTH_COLOR, ls='', label='Tuned for the benchmark (star)')
    ax.set_xscale('log')
    ax.set_yscale('log')
    style(ax, 'force noise at rest, std [N]', '10-90 % rise time of a 20 N step [ms]')
    ax.legend(frameon=False, fontsize=8)
    ax.set_title(f'Bandwidth against noise, noisy joint samples ({NOISE["velocity"]:g} rad/s, '
                 f'{NOISE["effort"]:g} N m)', fontsize=10, color=TEXT)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def figure_model_probability(rows, path):
    """rows: (scenario, runs, variant) of the step and ramp probabilities of the IMM with the ramp model, with the
    edges of the scenario's events."""
    imm, title = next((c, label) for c, _, label, _ in ESTIMATORS if 'IMM + ramp' in label)
    colors = {'step': next(col for c, _, _, col in ESTIMATORS if c == imm), 'ramp': '#6a4ce2'}
    fig, axes = plt.subplots(len(rows), 1, figsize=(11, 1.9 * len(rows) + 0.7), squeeze=False, sharey=True)
    for ax, (s, runs, variant) in zip(axes[:, 0], rows):
        t, _ = s.estimate(runs[imm])
        m = (t >= 0.0) & (t < s.end)
        for start, end, _ in s.wrench.events:
            for edge in (start, end):
                ax.axvline(edge + s.lag, color='#bbbbbb', lw=0.8, ls='--')
        for model, color in colors.items():
            if f'{model}_probability' in runs[imm]:
                ax.plot(t[m], runs[imm][f'{model}_probability'][m], color=color, lw=1.1, label=f'{model} model')
        ax.set_ylim(-0.03, 1.03)
        style(ax, 'probability', 'time [s]' if ax is axes[-1, 0] else None)
        ax.set_title(f'{s.name}, {variant}: {s.motion.description}; {s.wrench.description}', fontsize=8.5, color=TEXT,
                     loc='left')
    axes[0, 0].legend(frameon=False, fontsize=8, loc='upper left', ncol=2)  # no event before 4 s
    fig.suptitle(f'{title}: probabilities of the step and ramp models (dashed: the edges of the applied wrench)',
                 fontsize=11, color=TEXT)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def figure_step_errors(metrics, names, path):
    """The steady-state error of the force steps, at rest and while moving."""
    stepped = [n for n in names if 'step_joint_speed' in metrics[n]]
    groups = [(n, i, e['event']) for n in stepped for i, e in enumerate(metrics[n]['clean'][ESTIMATORS[0][0]]['steps'])
              if 'N m' not in e['event']]
    fig, ax = plt.subplots(figsize=(11, 4.2))
    width = 0.8 / len(ESTIMATORS)
    x = np.arange(len(groups))
    for k, (controller, _, label, color) in enumerate(ESTIMATORS):
        values = [metrics[n]['clean'][controller]['steps'][i]['steady_error'] for n, i, _ in groups]
        ax.bar(x + (k - (len(ESTIMATORS) - 1) / 2) * width, values, width * 0.92, color=color, label=label)
    ax.set_xticks(x, [f'{n}\n{event}\n{metrics[n]["step_joint_speed"][i]:.2f} rad/s' for n, i, event in groups],
                  fontsize=7.5)
    style(ax, 'steady-state force error [N]')
    ax.legend(frameon=False, fontsize=8)
    ax.set_title('Force steps: error over the last 0.5 s of each step, and the RMS joint speed then', fontsize=10,
                 color=TEXT)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def figure_rmse(metrics, names, path):
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2), sharey=True)
    width = 0.8 / len(ESTIMATORS)
    x = np.arange(len(names))
    for ax, variant in zip(axes, ['clean', 'noisy']):
        for i, (controller, _, label, color) in enumerate(ESTIMATORS):
            values = [metrics[n][variant][controller]['force_rmse'] for n in names]
            ax.bar(x + (i - (len(ESTIMATORS) - 1) / 2) * width, values, width * 0.92, color=color, label=label)
        ax.set_xticks(x, names, rotation=35, ha='right', fontsize=8)
        style(ax, 'force RMSE [N]' if variant == 'clean' else None)
        ax.set_title('as recorded (no sensor noise)' if variant == 'clean' else
                     f'with sensor noise ({NOISE["velocity"]:g} rad/s, {NOISE["effort"]:g} N m)',
                     fontsize=9, color=TEXT)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, fontsize=8, ncol=len(ESTIMATORS), loc='upper center',
               bbox_to_anchor=(0.5, 0.94))
    fig.suptitle('Force error over each scenario', fontsize=11, color=TEXT)
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    fig.savefig(path, dpi=150)
    plt.close(fig)


# ------------------------------------------------------------------------------------------------------ results

def fmt(x, digits=2):
    return '-' if x is None or (isinstance(x, float) and math.isnan(x)) else f'{x:.{digits}f}'


def table(lines, title, names, cell, variants=('clean', 'noisy'), intro=None):
    labels = [label for _, _, label, _ in ESTIMATORS]
    lines += ['', f'## {title}', '']
    if intro:
        lines += [intro, '']
    lines += ['| scenario | ' + ' | '.join(f'{l}, {v}' for v in variants for l in labels) + ' |',
              '|' + '---|' * (1 + len(variants) * len(labels))]
    for n in names:
        lines.append(f'| {n} | ' + ' | '.join(cell(n, v, c) for v in variants for c, _, _, _ in ESTIMATORS) + ' |')


def write_results(metrics, sweep, sweep_tuned, robustness, compute, live, truth, names, path):
    labels = [label for _, _, label, _ in ESTIMATORS]
    controllers = [c for c, _, _, _ in ESTIMATORS]
    lines = ['# UR5 benchmark results', '',
             'Generated by `analyze_ur5_benchmark.py` from the recorded scenarios; see [../README.md](../README.md) '
             'for the scenarios and the protocol. Clean: the joint samples as MuJoCo gives them, no sensor noise. '
             f'Noisy: white noise of {NOISE["position"]:g} rad, {NOISE["velocity"]:g} rad/s and {NOISE["effort"]:g} '
             'N m added to every 1 kHz sample (assumed values, not measured on hardware). Wrenches in the world axes.',
             '', '## Force and torque RMSE', '',
             '| scenario | ' + ' | '.join(f'{l}, clean' for l in labels) + ' | ' +
             ' | '.join(f'{l}, noisy' for l in labels) + ' |',
             '|' + '---|' * (1 + 2 * len(labels))]
    for n in names:
        cells = [f'{fmt(metrics[n][v][c]["force_rmse"])} N, {fmt(metrics[n][v][c]["torque_rmse"], 3)} N m'
                 for v in ['clean', 'noisy'] for c in controllers]
        lines.append(f'| {n} | ' + ' | '.join(cells) + ' |')

    m = metrics
    table(lines, 'External joint torque (6-D): RMSE of the torque vector [N m]', names,
          lambda n, v, c: fmt(m[n][v][c]['joint_torque_rmse'], 3),
          intro='Against $J(q)^T W$ of the applied wrench. The observer and the DKF estimate the joint torque; the '
                'wrench filters report $J^T \\hat W$, the torque their wrench explains.')
    table(lines, 'Valid fraction', names, lambda n, v, c: f'{100 * m[n][v][c]["valid_fraction"]:.1f} %',
          intro='The samples an estimator marks valid and publishes. The observer and the DKF require a relative '
                f'projection error of at most {RELATIVE_ERROR_THRESHOLD:g}; the wrench filters only the smallest '
                'singular value of $J$.')
    table(lines, 'Force and torque RMSE over the valid samples only', names,
          lambda n, v, c: f'{fmt(m[n][v][c]["force_rmse_valid"])} N, {fmt(m[n][v][c]["torque_rmse_valid"], 3)} N m',
          variants=('clean',), intro='What a consumer of the published topic sees: invalid samples are not published.')
    table(lines, 'Consistency with the observer joint torque', names,
          lambda n, v, c: f'{100 * m[n][v][c].get("consistent_fraction", float("nan")):.1f} %', variants=('clean',),
          intro='The fraction of samples where $\\|\\tau_{MO} - J^T \\hat W\\| / \\|\\tau_{MO}\\| \\le '
                f'{RELATIVE_ERROR_THRESHOLD:g}$: the observer\'s own check, applied to every estimator\'s wrench with '
                'the same joint torque.')
    for n in [n for n in names if 'r2' in m[n]['clean'][controllers[0]]]:
        joints = [j.replace('ur_arm_', '') for j in m[n]['joints']]
        lines += ['', f'## Arbitrary wrench ({n}, clean): $R^2$ per component and per joint', '',
                  '| component | ' + ' | '.join(labels) + ' |', '|' + '---|' * (1 + len(labels))]
        for k, a in enumerate(['fx', 'fy', 'fz', 'tx', 'ty', 'tz']):
            lines.append(f'| {a} | ' + ' | '.join(fmt(m[n]['clean'][c]['r2'][k]) for c in controllers) + ' |')
        for j, joint in enumerate(joints):
            lines.append(f'| {joint} | ' + ' | '.join(fmt(m[n]['clean'][c]['joint_r2'][j]) for c in controllers) +
                         ' |')

    lines += ['', '## Largest error on the axes without a wrench: force [N] / torque [N m]', '',
              f'Over the wrench components whose applied value has been zero for {QUIET_WINDOW:g} s or more: the '
              'transients on the other axes of a step, and what is read without contact. A contact threshold must '
              'exceed it to raise no false alarm.', '',
              '| scenario | ' + ' | '.join(f'{l}, clean' for l in labels) + ' | ' +
              ' | '.join(f'{l}, noisy' for l in labels) + ' |', '|' + '---|' * (1 + 2 * len(labels))]
    for n in names:
        cells = [f'{fmt(metrics[n][v][c]["off_axis_force_peak"])} / {fmt(metrics[n][v][c]["off_axis_torque_peak"], 3)}'
                 for v in ['clean', 'noisy'] for c in controllers]
        lines.append(f'| {n} | ' + ' | '.join(cells) + ' |')

    if 'hold_steps' in metrics:
        lines += ['', '## Steps (hold_steps, clean)', '', '| step | ' + ' | '.join(
            f'{l}: rise / overshoot / steady error' for l in labels) + ' |', '|' + '---|' * (1 + len(labels))]
    steps = {c: metrics['hold_steps']['clean'][c]['steps'] for c in controllers} if 'hold_steps' in metrics else {}
    for i, event in enumerate(steps.get(controllers[0], [])):
        cells = [f'{fmt(steps[c][i]["rise_ms"], 1)} ms / {fmt(steps[c][i]["overshoot_pct"], 1)} % / '
                 f'{fmt(steps[c][i]["steady_error"], 3)}' for c in controllers]
        lines.append(f'| {event["event"]} | ' + ' | '.join(cells) + ' |')

    stepped = [n for n in names if 'step_joint_speed' in metrics[n]]
    if stepped:
        lines += ['', '## Steady-state error of the steps, at rest and while moving (clean)', '',
                  'Norm of the mean error over the last 0.5 s of each step, and the RMS joint speed over that window: '
                  'the arm also sways under the pushes when it holds.', '',
                  '| scenario | step | joint speed | ' + ' | '.join(labels) + ' |', '|' + '---|' * (3 + len(labels))]
    for n in stepped:
        for i, event in enumerate(metrics[n]['clean'][controllers[0]]['steps']):
            unit = 'N m' if 'N m' in event['event'] else 'N'
            cells = [f'{fmt(metrics[n]["clean"][c]["steps"][i]["steady_error"], 3)} {unit}' for c in controllers]
            lines.append(f'| {n} | {event["event"]} | {metrics[n]["step_joint_speed"][i]:.2f} rad/s | ' +
                         ' | '.join(cells) + ' |')

    if 'hold_sines' in metrics:
        lines += ['', '## Sinusoids (hold_sines, clean)', '', '| frequency | ' + ' | '.join(
            f'{l}: amplitude ratio / phase' for l in labels) + ' |', '|' + '---|' * (1 + len(labels))]
    sines = {c: metrics['hold_sines']['clean'][c]['sines'] for c in controllers} if 'hold_sines' in metrics else {}
    for i, row in enumerate(sines.get(controllers[0], [])):
        cells = [f'{fmt(sines[c][i]["amplitude_ratio"], 3)} / {fmt(sines[c][i]["phase_deg"], 1)} deg'
                 for c in controllers]
        lines.append(f'| {row["frequency_hz"]:g} Hz | ' + ' | '.join(cells) + ' |')

    if 'hold_pulses' in metrics:
        lines += ['', '## Impacts (hold_pulses): detection delay at 5 N and peak / 30 N', '',
                  '| impact | ' + ' | '.join(f'{l}, clean' for l in labels) + ' | ' +
                  ' | '.join(f'{l}, noisy' for l in labels) + ' |', '|' + '---|' * (1 + 2 * len(labels))]
    pulses = metrics['hold_pulses']['clean'][controllers[0]]['pulses'] if 'hold_pulses' in metrics else []
    for i, row in enumerate(pulses):
        cells = [f'{fmt(metrics["hold_pulses"][v][c]["pulses"][i]["detection_ms"], 0)} ms / '
                 f'{fmt(metrics["hold_pulses"][v][c]["pulses"][i]["peak_ratio"], 2)}'
                 for v in ['clean', 'noisy'] for c in controllers]
        lines.append(f'| {row["event"]} | ' + ' | '.join(cells) + ' |')

    lines += ['', '## Free-space motion: the force read with no contact (RMS / 95th percentile / max)', '',
              '| scenario | ' + ' | '.join(f'{l}, clean' for l in labels) + ' | ' +
              ' | '.join(f'{l}, noisy' for l in labels) + ' |', '|' + '---|' * (1 + 2 * len(labels))]
    for n in names:
        if 'free' not in metrics[n]['clean'][controllers[0]]:
            continue
        cells = [f'{fmt(metrics[n][v][c]["free"]["force_rms"])} / {fmt(metrics[n][v][c]["free"]["force_p95"])} / '
                 f'{fmt(metrics[n][v][c]["free"]["force_max"])} N' for v in ['clean', 'noisy'] for c in controllers]
        lines.append(f'| {n} | ' + ' | '.join(cells) + ' |')

    if 'hold_steps' in metrics:
        lines += ['', '## At rest (hold_steps, first 3 s): bias and noise of the force', '',
                  '| | ' + ' | '.join(labels) + ' |', '|' + '---|' * (1 + len(labels))]
    for v in ['clean', 'noisy'] if 'hold_steps' in metrics else []:
        rest = [metrics['hold_steps'][v][c]['rest'] for c in controllers]
        lines.append(f'| {v} | ' + ' | '.join(f'bias {fmt(r["force_bias"], 3)} N, std {fmt(r["force_noise"], 3)} N'
                                              for r in rest) + ' |')

    lines += ['', '## Bandwidth against noise (hold_steps)', '',
              'Rise time from the clean replay, noise from the noisy one, for a sweep of each estimator\'s tuning at '
              'the matched settings, and for the tuning of ur5_estimators.yaml.', '',
              '| family | tuning | rise time | force noise std |', '|---|---|---|---|']
    for family, points in sweep.items():
        for p in points:
            lines.append(f'| {family} | {p["label"]} | {fmt(p["rise_ms"], 1)} ms | {fmt(p["force_noise"], 3)} N |')
    for p in sweep_tuned:
        lines.append(f'| {p["label"]} | tuned | {fmt(p["rise_ms"], 1)} ms | {fmt(p["force_noise"], 3)} N |')

    if robustness:
        lines += ['', '## Robustness to model errors (noisy): force RMSE / largest off-axis force error [N]', '',
                  'The estimators\' friction (fc, fv) and armature scaled against the identified values they run '
                  'with; the plant is unchanged.', '',
                  '| scenario | model | ' + ' | '.join(labels) + ' |', '|' + '---|' * (2 + len(labels))]
    for n in [n for n in ROBUST_SCENARIOS if robustness and n in names]:
        rows = [('identified', {c: metrics[n]['noisy'][c] for c in controllers})] + \
            [(variant, robustness[variant][n]) for variant in robustness]
        for variant, row in rows:
            cells = [f'{fmt(row[c]["force_rmse"])} / {fmt(row[c]["off_axis_force_peak"])}' for c in controllers]
            lines.append(f'| {n} | {variant} | ' + ' | '.join(cells) + ' |')

    lines += ['', '## Compute (replay, one update including the dynamics, all scenarios)', '',
              '| | median | p95 | p99 |', '|---|---|---|---|']
    for c, label in zip(controllers, labels):
        lines.append(f'| {label} | {fmt(compute[c]["median"], 1)} us | {fmt(compute[c]["p95"], 1)} us | '
                     f'{fmt(compute[c]["p99"], 1)} us |')
    lines += ['', '## Live controllers against the clean replay', '',
              'RMS and largest force difference after the first second. The replay fills the joint samples the '
              'realtime publisher dropped by linear interpolation, so it differs from the live controllers around '
              'them; elsewhere the two match.', '',
              '| scenario | filled samples | ' + ' | '.join(f'{l}: RMS / max' for l in labels) + ' |',
              '|' + '---|' * (2 + len(labels))]
    for n in names:
        first = live[n][controllers[0]]
        cells = [f'{live[n][c]["rms_force_difference"]:.1e} / {live[n][c]["max_force_difference"]:.1e} N'
                 for c in controllers]
        lines.append(f'| {n} | {first["filled_samples"]} of {first["samples"]} | ' + ' | '.join(cells) + ' |')
    lines += ['', '## Ground truth', '',
              'MuJoCo reports the wrench it applied for most sim steps; between them, the truth is the commanded '
              'wrench delayed by the lag that matches the reported samples best.', '',
              '| scenario | lag | reported samples matching the delayed command | samples with a reported truth |',
              '|---|---|---|---|']
    for n in names:
        lines.append(f'| {n} | {truth[n]["lag_ms"]:.0f} ms | {100 * truth[n]["lag_match"]:.2f} % | '
                     f'{100 * truth[n]["reported_fraction"]:.1f} % |')
    Path(path).write_text('\n'.join(lines) + '\n')


# --------------------------------------------------------------------------------------------------------- main

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--data', type=Path, default=HERE / 'data')
    parser.add_argument('--out', type=Path, default=HERE / 'results')
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    params = args.data / 'ur5_estimators.yaml'
    controllers = [(c, e) for c, e, _, _ in ESTIMATORS]
    names = [n for n in scenarios.SCENARIOS if (args.data / n / 'scenario.json').exists()]
    urdf = yaml.safe_load(params.read_text())['bench_momentum_observer']['ros__parameters']['urdfFile']

    metrics, runs, live, truth = {}, {}, {}, {}
    compute = {c: [] for c, _ in controllers}
    for seed, n in enumerate(names):
        s = Scenario(args.data / n, urdf)
        filled = fill_gaps(s.dir / 'joint_states.csv', s.dir / 'joint_states_filled.csv')
        add_noise(s.dir / 'joint_states_filled.csv', s.dir / 'joint_states_noisy.csv', seed)
        runs[n] = dict(
            scenario=s, clean=replay(params, s.dir / 'joint_states_filled.csv', s.dir / 'replay_clean', controllers),
            noisy=replay(params, s.dir / 'joint_states_noisy.csv', s.dir / 'replay_noisy', controllers))
        metrics[n] = {v: {c: score(s, runs[n][v][c], runs[n][v][OBSERVER]) for c, _ in controllers}
                      for v in ['clean', 'noisy']}
        metrics[n]['joints'] = runs[n]['clean'][OBSERVER]['joints']
        if s.wrench.name == 'steps':  # how fast the arm moves over the window of the steady error
            metrics[n]['step_joint_speed'] = [
                float(np.sqrt(np.mean(s.joint_speed[(s.joint_t >= end - 0.5) & (s.joint_t < end)] ** 2)))
                for _, end, _ in s.wrench.events]
        t = s.estimate(runs[n]['clean'][controllers[0][0]])[0]
        t = t[(t >= 0.0) & (t < s.end)]
        i = np.clip(np.searchsorted(s.truth_t, t - 1.0e-7), 0, len(s.truth_t) - 1)
        truth[n] = dict(lag_ms=1e3 * s.lag, lag_match=s.lag_match,
                        reported_fraction=float(np.mean(np.abs(s.truth_t[i] - t) < 1.0e-7)))
        live[n] = {}
        for c, _ in controllers:
            compute[c].append(runs[n]['clean'][c]['update_us'])
            t_live, w_live = s.live(c)
            r = runs[n]['clean'][c]
            t_replay, w_replay = s.estimate(r)
            common, i_live, i_replay = np.intersect1d(np.round(t_live, 6), np.round(t_replay, 6), return_indices=True)
            m = common > t_replay[0] + 1.0
            difference = np.linalg.norm(w_live[i_live][m][:, FORCE] - w_replay[i_replay][m][:, FORCE], axis=1)
            live[n][c] = dict(max_force_difference=float(difference.max()) if len(difference) else float('nan'),
                              rms_force_difference=float(np.sqrt(np.mean(difference ** 2))) if len(difference)
                              else float('nan'), filled_samples=filled, samples=len(r['t']))
        print(n, {c: round(metrics[n]['clean'][c]['force_rmse'], 3) for c, _ in controllers}, flush=True)

    compute = {c: dict(median=float(np.median(np.concatenate(v))), p95=float(np.percentile(np.concatenate(v), 95)),
                       p99=float(np.percentile(np.concatenate(v), 99))) for c, v in compute.items()}

    sweep, sweep_tuned = {}, []
    if 'hold_steps' in names:
        sweep_tuned = [dict(label=label, rise_ms=metrics['hold_steps']['clean'][c]['steps'][0]['rise_ms'],
                            force_noise=metrics['hold_steps']['noisy'][c]['rest']['force_noise'])
                       for c, _, label, _ in ESTIMATORS]
        s = runs['hold_steps']['scenario']
        families = sweep_params(params, args.data / 'sweep_estimators.yaml')
        everything = [(name, estimator) for points in families.values() for name, estimator, _ in points]
        clean = replay(args.data / 'sweep_estimators.yaml', s.dir / 'joint_states_filled.csv', s.dir / 'sweep_clean',
                       everything)
        noisy = replay(args.data / 'sweep_estimators.yaml', s.dir / 'joint_states_noisy.csv', s.dir / 'sweep_noisy',
                       everything)
        for family, points in families.items():
            sweep[family] = []
            for name, _, value in points:
                first = score(s, clean[name])['steps'][0]
                label = f'S_d {value:g}' if 'noise model' in family else f'{value:g} rad/s'
                sweep[family].append(dict(label=label, rise_ms=first['rise_ms'],
                                          force_noise=score(s, noisy[name])['rest']['force_noise']))

    robustness = {}
    for variant, factor in MODEL_ERRORS.items():
        path = args.data / f'model_error_{factor:g}.yaml'
        model_error_params(params, path, factor)
        robustness[variant] = {}
        for n in [n for n in ROBUST_SCENARIOS if n in names]:
            s = runs[n]['scenario']
            prefix = s.dir / f'robust_{factor:g}'
            out = replay(path, s.dir / 'joint_states_noisy.csv', prefix, controllers)
            robustness[variant][n] = {c: score(s, out[c]) for c, _ in controllers}
            for c, _ in controllers:
                Path(f'{prefix}_{c}.csv').unlink()
        print(variant, {n: {c: round(v['force_rmse'], 3) for c, v in row.items()}
                        for n, row in robustness[variant].items()}, flush=True)

    (args.out / 'metrics.json').write_text(json.dumps(dict(
        metrics=metrics, sweep=sweep, sweep_tuned=sweep_tuned, robustness=robustness, compute=compute, live=live,
        truth=truth, noise=NOISE), indent=1))
    write_results(metrics, sweep, sweep_tuned, robustness, compute, live, truth, names, args.out / 'results.md')

    clean = {n: runs[n]['clean'] for n in names}
    if 'hold_steps' in names:
        figure_steps(runs['hold_steps']['scenario'], clean['hold_steps'], args.out / 'hold_steps.png')
    if 'hold_ramp' in names and 'hold_pulses' in names:
        figure_ramp_pulses(runs['hold_ramp']['scenario'], clean['hold_ramp'], runs['hold_pulses']['scenario'],
                           clean['hold_pulses'], args.out / 'hold_ramp_pulses.png')
    if 'hold_sines' in names:
        figure_sines(runs['hold_sines']['scenario'], clean['hold_sines'],
                     {c: metrics['hold_sines']['clean'][c] for c, _ in controllers}, args.out / 'hold_sines.png')
    free = [(runs[n]['scenario'], clean[n], (0.0, runs[n]['scenario'].end), [None]) for n in
            ['slow_free', 'fast_free', 'reversal_free'] if n in names]
    if free:
        figure_motion(free, args.out / 'free_motion.png', 'Free-space motion: the force read with no contact')
    moving = [(runs[n]['scenario'], clean[n], (2.0, runs[n]['scenario'].end), components) for n, components in
              [('slow_steps', [0, 1, 2, 5]), ('fast_sines', [0])] if n in names]
    if moving:
        figure_motion(moving, args.out / 'motion_interaction.png', 'Wrench at the tool while the arm moves')
    if sweep:
        figure_tradeoff(sweep, sweep_tuned, args.out / 'bandwidth_noise.png')
    figure_rmse(metrics, names, args.out / 'rmse.png')
    if any('IMM + ramp' in label for _, _, label, _ in ESTIMATORS):
        rows = [(runs[n]['scenario'], runs[n][v], v) for n, v in
                [('hold_steps', 'clean'), ('hold_steps', 'noisy'), ('hold_ramp', 'noisy'), ('hold_sines', 'noisy'),
                 ('slow_steps', 'noisy'), ('fast_free', 'noisy'), ('reversal_free', 'noisy')] if n in names]
        figure_model_probability(rows, args.out / 'model_probability.png')
    if any('step_joint_speed' in metrics[n] for n in names):
        figure_step_errors(metrics, names, args.out / 'step_errors.png')
    for n in names:
        figure_joint_torque(runs[n]['scenario'], clean[n], metrics[n]['clean'], args.out / f'{n}_joint_torque.png')
        if runs[n]['scenario'].wrench.name == 'arbitrary':
            figure_arbitrary(runs[n]['scenario'], clean[n], metrics[n]['clean'], args.out / f'{n}.png')
    print('results in', args.out)


if __name__ == '__main__':
    main()
