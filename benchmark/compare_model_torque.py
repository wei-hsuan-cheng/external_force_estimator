#!/usr/bin/env python3
"""Check the estimators' dynamics model against the MuJoCo plant: the joint torque MuJoCo measured against the torque
each model predicts from the recorded motion and the applied wrench.

Two models, on the same rigid-body dynamics (Pinocchio, the URDF of the estimators):

  estimator  armature and friction of the estimators (the parameter file of the recording): smooth Coulomb and viscous
             (and Stribeck, if set), tau_f = fc tanh(v / eps) + fv v + as exp(-(v / vs)^2) tanh(v / eps)
  MJCF       armature, damping and frictionloss of the plant's MJCF joints, the law MuJoCo applies while a joint
             slides: tau_f = frictionloss sign(v) + damping v (zero dry friction below 1 mrad/s)

  predicted motor torque = RNEA(q, v, a) + armature a + tau_f(v) - J^T W

with a the backward difference of the recorded velocities and W the applied wrench. Measured minus predicted is what an estimator with that
model reads as external torque in free motion. At rest MuJoCo's frictionloss is a constraint that holds anything up
to frictionloss: neither model predicts it.

  source <workspace>/install/setup.bash
  python3 run_ur5_benchmark.py --scenarios excite_free
  python3 compare_model_torque.py [--data benchmark/data] [--results benchmark/results] [--mjcf <body.xml>]
                                  [--scenarios excite_free fast_free hold_ramp]

Writes <results>/model_torque_<scenario>.png and <results>/model_torque.md.
"""
import argparse
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pinocchio as pin  # noqa: E402
import yaml  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_ur5_benchmark as bench  # noqa: E402

SCENARIOS = ['excite_free', 'fast_free', 'hold_ramp']
REST = 0.01          # [rad/s] below which a sample counts as at rest in the table
DRY_THRESHOLD = 1e-3  # [rad/s] below which the MJCF model applies no dry friction
COLORS = {'measured': '#222222', 'estimator': '#d1495b', 'mjcf': '#2e86ab'}


def default_mjcf():
    from ament_index_python.packages import get_package_share_directory
    return (Path(get_package_share_directory('dynamics_mpc_controller')) / 'description' / 'ur5' / 'mujoco'
            / 'components' / 'ur5_body.xml')


def mjcf_joints(path, joints):
    """[armature, damping, frictionloss] of the joints; attributes left out fall back to the joint's default class
    in the same file, then to 0 (MuJoCo's default)."""
    root = ET.parse(path).getroot()
    defaults = {}
    for d in root.iter('default'):
        j = d.find('joint')
        if d.get('class') and j is not None:
            defaults[d.get('class')] = j.attrib
    out = {}
    for j in root.iter('joint'):
        name = j.get('name')
        if name in joints:
            base = defaults.get(j.get('class'), {})
            out[name] = tuple(float(j.get(k, base.get(k, 0.0))) for k in ('armature', 'damping', 'frictionloss'))
    missing = [n for n in joints if n not in out]
    if missing:
        raise RuntimeError(f'{path} has no joint {missing}')
    return np.array([out[n] for n in joints]).T  # armature, damping, frictionloss


class Models:
    def __init__(self, params, mjcf):
        p = yaml.safe_load(Path(params).read_text())['bench_momentum_observer']['ros__parameters']
        f = p['jointFriction']
        self.joints = p['jointNames']
        self.urdf = p['urdfFile']
        n = len(self.joints)
        self.armature = np.array(p['armature'])
        self.fc, self.fv = np.array(f['fc']), np.array(f['fv'])
        self.as_ = np.array(f.get('as', [0.0] * n))
        self.vs = np.array(f.get('vs', [1.0] * n))
        self.eps = f['coulombEpsilon']
        self.mj_armature, self.mj_damping, self.mj_friction = mjcf_joints(mjcf, self.joints)

    def estimator(self, rigid, a, v):
        s = np.tanh(v / self.eps)
        return rigid + self.armature * a + self.fc * s + self.fv * v + self.as_ * np.exp(-(v / self.vs) ** 2) * s

    def mjcf(self, rigid, a, v):
        return (rigid + self.mj_armature * a + self.mj_damping * v
                + self.mj_friction * np.sign(v) * (np.abs(v) > DRY_THRESHOLD))

    def table(self):
        rows = ['| joint | armature est. / MJCF [kg m²] | Coulomb fc / frictionloss [N m] | viscous fv / damping '
                '[N m s/rad] | Stribeck as [N m] (MJCF: none) |', '|---|---|---|---|---|']
        for k in range(len(self.joints)):
            rows.append(f'| {k + 1} | {self.armature[k]:.3f} / {self.mj_armature[k]:.3f} | {self.fc[k]:.3f} / '
                        f'{self.mj_friction[k]:.3f} | {self.fv[k]:.3f} / {self.mj_damping[k]:.3f} | {self.as_[k]:.3f} |')
        return rows


def analyze(directory, models):
    s = bench.Scenario(directory, models.urdf)
    header, raw = bench.load_csv(directory / 'joint_states.csv')
    _, first = np.unique(raw[:, 0], return_index=True)  # one sample per stamp
    raw = raw[first]
    joints = models.joints
    t = raw[:, 0] - s.t0
    q, v, effort = (raw[:, [header.index(f'{j}.{k}') for j in joints]] for k in ('position', 'velocity', 'effort'))
    # Each effort sample is the torque that took the velocity from the previous sample to this one: a backward
    # difference lines the acceleration up with it (a central one leaves the torque chatter of the controller in).
    a = np.vstack([np.zeros((1, v.shape[1])), np.diff(v, axis=0) / np.diff(t)[:, None]])
    model = pin.buildModelFromUrdf(str(models.urdf))
    data = model.createData()
    order = [joints.index(model.names[j]) for j in range(1, model.njoints)]
    rigid = np.empty_like(q)
    for i in range(len(t)):
        rigid[i][order] = pin.rnea(model, data, q[i][order], v[i][order], a[i][order])
    rigid -= s.torque_truth_at(t, joints)
    keep = (t >= 0.5) & (t <= s.end)
    return dict(name=s.name, t=t[keep], v=v[keep], measured=effort[keep],
                estimator=models.estimator(rigid, a, v)[keep], mjcf=models.mjcf(rigid, a, v)[keep])


def rms(x):
    return float(np.sqrt(np.mean(x ** 2))) if len(x) else float('nan')


def errors(r):
    """{model: [n_joints, 3]}: RMS of measured - predicted over moving samples, samples at rest, all."""
    out = {}
    for m in ('estimator', 'mjcf'):
        e = r['measured'] - r[m]
        rest = np.abs(r['v']) < REST
        out[m] = np.array([[rms(e[~rest[:, k], k]), rms(e[rest[:, k], k]), rms(e[:, k])] for k in range(e.shape[1])])
    return out, (np.abs(r['v']) < REST).mean(axis=0)


def figure(r, models, path):
    n = r['measured'].shape[1]
    fig, axes = plt.subplots(n, 2, figsize=(15, 2.1 * n), sharex=True, gridspec_kw={'width_ratios': [3, 2]})
    for k in range(n):
        ax, ax2 = axes[k]
        ax.plot(r['t'], r['measured'][:, k], color=COLORS['measured'], lw=1.2, label='MuJoCo, measured')
        ax.plot(r['t'], r['estimator'][:, k], color=COLORS['estimator'], lw=0.9,
                label='estimator model (identified armature and friction)')
        ax.plot(r['t'], r['mjcf'][:, k], color=COLORS['mjcf'], lw=0.9, ls='--',
                label='MJCF model (frictionloss + damping)')
        ax.set_ylabel(f'{models.joints[k].replace("ur_arm_", "").replace("_joint", "")} [N m]', fontsize=8)
        ax.grid(alpha=0.3)
        ax2.plot(r['t'], r['measured'][:, k] - r['estimator'][:, k], color=COLORS['estimator'], lw=0.8,
                 label='measured - estimator model')
        ax2.plot(r['t'], r['measured'][:, k] - r['mjcf'][:, k], color=COLORS['mjcf'], lw=0.8, ls='--',
                 label='measured - MJCF model')
        for sign in (1, -1):
            ax2.axhline(sign * models.mj_friction[k], color='gray', lw=0.6, ls=':',
                        label='± frictionloss (stiction bound)' if sign > 0 else None)
        ax2.grid(alpha=0.3)
        if k == 0:
            ax.set_title(f'{r["name"]}: joint torque, measured and predicted')
            ax2.set_title('measured - predicted (read as external torque)')
            ax.legend(loc='upper right', fontsize=7, ncol=3)
            ax2.legend(loc='upper right', fontsize=7, ncol=3)
    axes[-1, 0].set_xlabel('t [s]')
    axes[-1, 1].set_xlabel('t [s]')
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--data', type=Path, default=HERE / 'data')
    parser.add_argument('--results', type=Path, default=HERE / 'results')
    parser.add_argument('--mjcf', type=Path, default=None, help='MJCF with the arm joints (the plant)')
    parser.add_argument('--scenarios', nargs='*', default=SCENARIOS)
    args = parser.parse_args()
    args.results.mkdir(parents=True, exist_ok=True)
    models = Models(args.data / 'ur5_estimators.yaml', args.mjcf or default_mjcf())

    lines = ['# Dynamics model check', '',
             'Joint torque MuJoCo measured against the torque each model predicts from the recorded motion and the '
             'applied wrench (compare_model_torque.py). RMS of measured - predicted [N m], over the samples moving '
             f'(|v| >= {REST} rad/s) and at rest.', '', '## Parameters', ''] + models.table()
    for name in args.scenarios:
        if not (args.data / name / 'scenario.json').exists():
            print(f'{name}: not recorded, skipped')
            continue
        r = analyze(args.data / name, models)
        figure(r, models, args.results / f'model_torque_{name}.png')
        e, rest = errors(r)
        lines += ['', f'## {name}', '', f'![{name}](model_torque_{name}.png)', '',
                  '| joint | at rest [%] | estimator, moving | estimator, at rest | MJCF, moving | MJCF, at rest |',
                  '|---|---|---|---|---|---|']
        for k in range(len(models.joints)):
            lines.append(f'| {k + 1} | {100 * rest[k]:.0f} | {e["estimator"][k, 0]:.2f} | {e["estimator"][k, 1]:.2f} '
                         f'| {e["mjcf"][k, 0]:.2f} | {e["mjcf"][k, 1]:.2f} |')
        print(f'{name}: done')
    (args.results / 'model_torque.md').write_text('\n'.join(lines).replace('nan', '–') + '\n')


if __name__ == '__main__':
    main()
