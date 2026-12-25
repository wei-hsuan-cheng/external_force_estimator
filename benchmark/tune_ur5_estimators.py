#!/usr/bin/env python3
"""Tune every estimator of ur5_estimators.yaml for the lowest wrench error under the assumed sensor noise.

Objective, on the noisy replay: the mean over the recorded scenarios of the force RMSE [N] plus the torque RMSE [N m]
over 0.1 m (the ratio of the benchmark's force and torque steps), plus the mean of the largest error on the axes
without a wrench, force [N] plus torque [N m] over 0.1 m (analyze_ur5_benchmark.off_axis_peaks): the transients on the
other axes of a step and the false readings without contact, which a contact threshold must exceed (--objective
rmse leaves the peaks out). The noise has other
seeds than the ones of analyze_ur5_benchmark.py, which scores the tuned estimators on its own noise. Without noise the
best tuning is the fastest one; the optimum is set by the assumed noise (analyze_ur5_benchmark.NOISE).

Search: compass search in the logarithm of each parameter, from the tuning in ur5_estimators.yaml and, for the
Kalman filters, from the noise model of the analysis too. Every iteration tries one step up and down along each
parameter, moves to the best candidate if it lowers the objective (and lengthens that step), and halves the steps if
none does. The candidates of all estimators share one replay pass per scenario. A Kalman filter depends on the ratios
of its noise parameters only, so its disturbance (DKF) or force (wrench KF) process noise keeps its value and sets the
scale. Parameters that may be zero (momentum process noise, velocity noise) are zero at the lower bound. Per-joint
parameters stay equal on every joint, so the observer and the DKF keep the same bandwidth along every joint direction.

  source <workspace>/install/setup.bash
  python3 tune_ur5_estimators.py [--data benchmark/data] [--out benchmark/results] [--work /tmp/efe_tune]
                                 [--controllers bench_momentum_wrench_imm ...] [--objective rmse+peaks|rmse]

Writes <out>/tuning.md, <out>/tuning.json and <data>/tuned_estimators.yaml (ur5_estimators.yaml with the tuned values).
With --controllers only those are tuned; the others keep their values and their entries of <out>/tuning.json.
"""
import argparse
import copy
import json
import math
import os
import shutil
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze_ur5_benchmark as bench  # noqa: E402
import scenarios  # noqa: E402

HERE = Path(__file__).resolve().parent
LEVER = 0.1  # [m]: torque errors / LEVER are added to the force errors
TUNING_SEED = 1000  # + the scenario index; analyze_ur5_benchmark.py uses the index
CHUNK = 6  # estimators per replay call: the outputs are about 12 MB each and are deleted once scored


@dataclass
class Parameter:
    name: str  # parameter of the controller; a dot separates a group (multipleModel.stepBandwidth)
    lower: float  # bound; zero at the lower bound when zero_at_lower
    upper: float
    step: float  # initial step of the logarithm
    zero_at_lower: bool = False
    per_joint: bool = True


WRENCH_KF = [  # forceProcessNoise sets the scale
    Parameter('torqueProcessNoise', 1.0e-6, 1.0e4, math.log(4.0), per_joint=False),
    Parameter('momentumMeasurementStdDev', 1.0e-8, 1.0, math.log(2.0)),
    Parameter('momentumProcessNoise', 1.0e-8, 1.0e-1, math.log(10.0), zero_at_lower=True),
    Parameter('velocityStdDev', 1.0e-4, 1.0, math.log(3.0), zero_at_lower=True),
    Parameter('velocityFilterCutoffHz', 2.0, 400.0, math.log(1.5), per_joint=False),
]
IMM = WRENCH_KF + [  # the step and ramp priors scale with the momentum noise
    Parameter('multipleModel.stepBandwidth', 10.0, 3000.0, math.log(1.5), per_joint=False),
    Parameter('multipleModel.stepMeanDuration', 1.0e-3, 2.0, math.log(2.0), per_joint=False),
    Parameter('multipleModel.holdMeanDuration', 0.05, 100.0, math.log(3.0), per_joint=False),
]
SEARCH = {  # by controller
    'bench_momentum_observer': [
        Parameter('observerGains', 5.0, 2000.0, math.log(1.5)),
        Parameter('velocityFilterCutoffHz', 2.0, 400.0, math.log(1.5), per_joint=False),
    ],
    'bench_momentum_dkf': [  # disturbanceProcessNoise sets the scale
        Parameter('momentumMeasurementStdDev', 1.0e-8, 1.0, math.log(2.0)),
        Parameter('momentumProcessNoise', 1.0e-8, 1.0e-1, math.log(10.0), zero_at_lower=True),
        Parameter('velocityStdDev', 1.0e-4, 1.0, math.log(3.0), zero_at_lower=True),
        Parameter('velocityFilterCutoffHz', 2.0, 400.0, math.log(1.5), per_joint=False),
    ],
    'bench_momentum_wrench_kf': WRENCH_KF,
    'bench_momentum_wrench_imm': IMM,
    'bench_momentum_wrench_imm_ramp': IMM + [
        Parameter('multipleModel.rampBandwidth', 3.0, 1000.0, math.log(1.5), per_joint=False),
        Parameter('multipleModel.rampMeanDuration', 1.0e-3, 100.0, math.log(2.0), per_joint=False),
    ],
}
# Starting points: the tuning of ur5_estimators.yaml ({}), and for the Kalman filters the noise model of the analysis
# (the velocity noise, the torque noise as momentum process noise, no momentum noise floor).
NOISE_MODEL = dict(momentumMeasurementStdDev=1.0e-6, momentumProcessNoise=bench.NOISE['effort'] ** 2 * bench.H,
                   velocityStdDev=bench.NOISE['velocity'])
# The IMM starts from a quiet hold model in ur5_estimators.yaml (the matched wrench KF slowed to about 25 rad/s), from
# a hold model of about 30 rad/s under the noise model, and from a slower ramp model: the ramp model takes over only in
# a narrow band of its bandwidth, below which the objective does not change.
NOISE_HOLD = dict(NOISE_MODEL, torqueProcessNoise=0.13)
SLOW_RAMP = {'multipleModel.rampBandwidth': 10.0}
STARTS = {'bench_momentum_observer': [{}], 'bench_momentum_dkf': [{}, NOISE_MODEL],
          'bench_momentum_wrench_kf': [{}, NOISE_MODEL], 'bench_momentum_wrench_imm': [{}, NOISE_HOLD],
          'bench_momentum_wrench_imm_ramp': [{}, NOISE_HOLD, SLOW_RAMP]}
EXPANSION = 1.5  # a successful step grows by this factor, up to twice its initial length
MIN_STEP_FRACTION = 1.0 / 8.0  # stop once every step is below this fraction of its initial value


def value_of(p, x):
    """Parameter value of the logarithm x (clipped to the bounds)."""
    x = min(max(x, math.log(p.lower)), math.log(p.upper))
    return 0.0 if p.zero_at_lower and x <= math.log(p.lower) + 1.0e-9 else math.exp(x)


def log_of(p, value):
    return math.log(p.lower) if value <= 0.0 else min(max(math.log(value), math.log(p.lower)), math.log(p.upper))


def first(value):
    return value[0] if isinstance(value, list) else value


def get_param(params, name):
    for key in name.split('.'):
        params = params[key]
    return params


def set_param(params, name, value):
    *groups, key = name.split('.')
    for group in groups:
        params = params.setdefault(group, {})
    params[key] = value


def controller_params(base, controller, x, joints):
    params = copy.deepcopy(base)
    for p, xi in zip(SEARCH[controller], x):
        v = value_of(p, xi)
        set_param(params, p.name, [v] * joints if p.per_joint else v)
    return params


# --------------------------------------------------------------------------------------------- scoring in workers

_SCENARIOS = {}


def scenario(directory, urdf):
    if directory not in _SCENARIOS:
        s = bench.Scenario(Path(directory), urdf)
        _SCENARIOS[directory] = dict(s=s, truth={})
    return _SCENARIOS[directory]


def load_wrench(path):
    with open(path) as f:
        header = f.readline().strip().split(',')
    names = ['t'] + ['wrench.' + n for n in ['force.x', 'force.y', 'force.z', 'torque.x', 'torque.y', 'torque.z']]
    data = np.loadtxt(path, delimiter=',', skiprows=1, usecols=[header.index(n) for n in names], ndmin=2)
    return data[:, 0], data[:, 1:7]


def evaluate(task):
    """Replays one chunk of candidates on one scenario; returns {candidate: (force RMSE, torque RMSE, largest
    off-axis force error, largest off-axis torque error)}."""
    directory, urdf, params, samples, work, candidates = task
    entry = scenario(directory, urdf)
    s = entry['s']
    prefix = Path(work) / f'{Path(directory).name}_{candidates[0][0]}'
    command = [str(bench.REPLAY), '--params', str(params), '--input', str(samples), '--output-prefix', str(prefix)]
    for name, estimator in candidates:
        command += ['--estimator', f'{name}:{estimator}']
    try:
        bench.run_replay(command)
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired):  # a tuning the filter rejects (for example
        for name, _ in candidates:  # a covariance that is not positive definite) scores as infinitely bad
            Path(f'{prefix}_{name}.csv').unlink(missing_ok=True)
        return {name: (math.inf,) * 4 for name, _ in candidates}
    out = {}
    for name, _ in candidates:
        path = Path(f'{prefix}_{name}.csv')
        t, w = load_wrench(path)
        path.unlink()
        t, w = s.estimate(dict(t=t, wrench=w))
        m = (t >= 0.0) & (t < s.end)
        key = (len(t), round(float(t[0]), 6))
        if key not in entry['truth']:
            entry['truth'][key] = s.truth_at(t[m])
        truth = entry['truth'][key]
        err = w[m] - truth
        out[name] = (bench.rms(err[:, bench.FORCE]), bench.rms(err[:, bench.TORQUE]),
                     *bench.off_axis_peaks(t[m], err, truth))
    return out


WITH_PEAKS = True  # --objective rmse+peaks (the default); rmse leaves the off-axis peaks out


def objective(per_scenario):
    """The mean over the scenarios of force RMSE + torque RMSE / LEVER; with WITH_PEAKS plus the mean of the largest
    off-axis force error + the largest off-axis torque error / LEVER."""
    error = float(np.mean([f + t / LEVER for f, t, _, _ in per_scenario]))
    return error + (float(np.mean([fp + tp / LEVER for _, _, fp, tp in per_scenario])) if WITH_PEAKS else 0.0)


# ------------------------------------------------------------------------------------------------------ search

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--data', type=Path, default=HERE / 'data')
    parser.add_argument('--out', type=Path, default=HERE / 'results')
    parser.add_argument('--work', type=Path, default=Path('/tmp/efe_tune'))
    parser.add_argument('--workers', type=int, default=5)
    parser.add_argument('--max-iterations', type=int, default=40)
    parser.add_argument('--controllers', nargs='*', default=[c for c, _, _, _ in bench.ESTIMATORS])
    parser.add_argument('--objective', choices=['rmse+peaks', 'rmse'], default='rmse+peaks')
    args = parser.parse_args()
    global WITH_PEAKS
    WITH_PEAKS = args.objective == 'rmse+peaks'
    args.work.mkdir(parents=True, exist_ok=True)
    base_file = args.data / 'ur5_estimators.yaml'
    base = yaml.safe_load(base_file.read_text())
    urdf = base['bench_momentum_observer']['ros__parameters']['urdfFile']
    names = [n for n in scenarios.SCENARIOS if (args.data / n / 'scenario.json').exists()]
    controllers = [(c, e) for c, e, _, _ in bench.ESTIMATORS if c in args.controllers]
    previous = {}  # the entries of the estimators not tuned now
    if len(controllers) < len(bench.ESTIMATORS):
        previous = json.loads((args.out / 'tuning.json').read_text())['estimators']
    joints = len(base['bench_momentum_observer']['ros__parameters']['jointNames'])

    # Noisy samples with the tuning seeds, and with the seeds of the analysis for the final check.
    inputs = {}
    for i, n in enumerate(names):
        filled = args.data / n / 'joint_states_filled.csv'
        if not filled.exists():
            bench.fill_gaps(args.data / n / 'joint_states.csv', filled)
        inputs[n] = {}
        for kind, seed in [('tuning', TUNING_SEED + i), ('analysis', i)]:
            inputs[n][kind] = args.work / f'{n}_{kind}.csv'
            bench.add_noise(filled, inputs[n][kind], seed)

    pool = ProcessPoolExecutor(args.workers)  # one pool: every worker loads a scenario once

    def run(candidates, kind):
        """candidates: {name: (controller, x)} -> {name: [evaluate()'s errors per scenario]}."""
        params = args.work / 'candidates.yaml'
        params.write_text(yaml.safe_dump({name: {'ros__parameters': controller_params(
            base[c]['ros__parameters'], c, x, joints)} for name, (c, x) in candidates.items()},
            sort_keys=False))
        listed = [(name, dict(controllers)[c]) for name, (c, _) in candidates.items()]
        tasks = [(str(args.data / n), urdf, str(params), str(inputs[n][kind]), str(args.work), listed[k:k + CHUNK])
                 for n in names for k in range(0, len(listed), CHUNK)]
        results = {name: [] for name in candidates}
        for out in pool.map(evaluate, tasks):
            for name, value in out.items():
                results[name].append(value)
        return results

    state = {}  # one search per estimator and starting point
    for c, e in controllers:
        p = base[c]['ros__parameters']
        for j, overrides in enumerate(STARTS[c]):
            x = [log_of(q, first(overrides.get(q.name, get_param(p, q.name)))) for q in SEARCH[c]]
            state[f'{c}__s{j}'] = dict(controller=c, estimator=e, x0=list(x), x=x, steps=[q.step for q in SEARCH[c]],
                                       f=None, history=[], done=False)

    first_pass = run({f'{k}__center': (st['controller'], st['x']) for k, st in state.items()}, 'tuning')
    for k, st in state.items():
        st['f'] = objective(first_pass[f'{k}__center'])
        st['history'].append(dict(iteration=0, objective=st['f'], x=list(st['x'])))
        print(f'{k}: start {st["f"]:.4f}', flush=True)

    for iteration in range(1, args.max_iterations + 1):
        candidates = {}
        for k, st in state.items():
            if st['done']:
                continue
            for i, q in enumerate(SEARCH[st['controller']]):
                for sign in (1.0, -1.0):
                    x = list(st['x'])
                    x[i] = min(max(x[i] + sign * st['steps'][i], math.log(q.lower)), math.log(q.upper))
                    if abs(x[i] - st['x'][i]) > 1.0e-12:
                        candidates[f'{k}__{iteration}_{i}_{"up" if sign > 0 else "down"}'] = (st['controller'], x, i)
        if not candidates:
            break
        results = run({name: (c, x) for name, (c, x, _) in candidates.items()}, 'tuning')
        for k, st in state.items():
            if st['done']:
                continue
            initial = [q.step for q in SEARCH[st['controller']]]
            tried = {name: objective(v) for name, v in results.items() if name.startswith(k + '__')}
            winner = min(tried, key=tried.get) if tried else None
            if winner is not None and tried[winner] < st['f'] - 1.0e-6:
                _, x, i = candidates[winner]
                st['x'], st['f'] = list(x), tried[winner]
                st['steps'][i] = min(st['steps'][i] * EXPANSION, 2.0 * initial[i])
            else:
                st['steps'] = [step / 2.0 for step in st['steps']]
            st['history'].append(dict(iteration=iteration, objective=st['f'], x=list(st['x'])))
            st['done'] = all(step < MIN_STEP_FRACTION * s0 for step, s0 in zip(st['steps'], initial))
            print(f'{k}: iteration {iteration} objective {st["f"]:.4f}' + (' (done)' if st['done'] else ''),
                  flush=True)
        if all(st['done'] for st in state.values()):
            break

    # The best search of each estimator; its start in ur5_estimators.yaml and its tuning, on the tuning noise and on
    # the noise of the analysis.
    best = {c: min((st for st in state.values() if st['controller'] == c), key=lambda st: st['f'])
            for c, _ in controllers}
    final = {}
    for kind in ['tuning', 'analysis']:
        out = run({f'{c}__{which}': (c, state[f'{c}__s0']['x0'] if which == 'start' else best[c]['x'])
                   for c in best for which in ['start', 'tuned']}, kind)
        for name, v in out.items():
            final.setdefault(name, {})[kind] = dict(objective=objective(v), per_scenario=dict(zip(names, v)))

    tuned = copy.deepcopy(base)
    report = {}
    for c, _, _, _ in bench.ESTIMATORS:
        if c in previous and c not in args.controllers:
            report[c] = previous[c]
    for c, e in controllers:
        x0, x1 = state[f'{c}__s0']['x0'], best[c]['x']
        tuned[c]['ros__parameters'] = controller_params(base[c]['ros__parameters'], c, x1, joints)
        report[c] = dict(
            estimator=e,
            parameters={q.name: dict(start=value_of(q, a), tuned=value_of(q, b), lower=q.lower, upper=q.upper,
                                     at_bound=b <= math.log(q.lower) + 1.0e-9 or b >= math.log(q.upper) - 1.0e-9)
                        for q, a, b in zip(SEARCH[c], x0, x1)},
            searches=[dict(start=STARTS[c][j] or 'ur5_estimators.yaml', start_objective=st['history'][0]['objective'],
                           objective=st['f'], iterations=len(st['history']) - 1, converged=st['done'],
                           history=st['history'])
                      for j, st in enumerate(other for other in state.values() if other['controller'] == c)],
            start=final[f'{c}__start'], tuned=final[f'{c}__tuned'])
    report = {c: report[c] for c, _, _, _ in bench.ESTIMATORS if c in report}
    (args.data / 'tuned_estimators.yaml').write_text(yaml.safe_dump(tuned, sort_keys=False))
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / 'tuning.json').write_text(json.dumps(dict(objective=args.objective, lever_m=LEVER, noise=bench.NOISE, scenarios=names,
                                                          estimators=report), indent=1))
    write_report(report, names, args.out / 'tuning.md', args.objective)
    pool.shutdown()
    shutil.rmtree(args.work, ignore_errors=True)
    print('tuned parameters in', args.data / 'tuned_estimators.yaml', flush=True)


def write_report(report, names, path, objective_name='rmse+peaks'):
    label = {c: l for c, _, l, _ in bench.ESTIMATORS}
    lines = ['# Tuning of the UR5 benchmark estimators', '',
             'Generated by `tune_ur5_estimators.py`. Objective: the mean over the scenarios of force RMSE + torque '
             f'RMSE / {LEVER:g} m' + (', plus the mean of the largest error on the axes without a wrench, force + '
                                     f'torque / {LEVER:g} m' if objective_name == 'rmse+peaks' else '') +
             f', on the noisy replay (noise {bench.NOISE["position"]:g} rad, '
             f'{bench.NOISE["velocity"]:g} rad/s, {bench.NOISE["effort"]:g} N m per sample). "Tuning noise" is the '
             'noise the search saw, "other '
             'noise" the seeds of analyze_ur5_benchmark.py. Per-joint parameters are equal on every joint.', '',
             '## Objective', '', '| estimator | start, tuning noise | tuned, tuning noise | start, other noise | '
             'tuned, other noise |', '|---|---|---|---|---|']
    for c, r in report.items():
        start, tuned = r['start'], r['tuned']
        lines.append(f'| {label[c]} | {start["tuning"]["objective"]:.3f} | {tuned["tuning"]["objective"]:.3f} | '
                     f'{start["analysis"]["objective"]:.3f} | {tuned["analysis"]["objective"]:.3f} |')
    lines += ['', '## Searches', '', '| estimator | start | objective at the start | tuned | iterations |',
              '|---|---|---|---|---|']
    for c, r in report.items():
        for search in r['searches']:
            start = search['start']
            where = (start if isinstance(start, str) else 'noise model' if 'momentumMeasurementStdDev' in start else
                     ', '.join(f'`{k}` {v:g}' for k, v in start.items()))
            lines.append(f'| {label[c]} | {where} | {search["start_objective"]:.3f} | {search["objective"]:.3f} | '
                         f'{search["iterations"]}{"" if search["converged"] else " (stopped)"} |')
    lines += ['', '## Parameters', '', '| estimator | parameter | start | tuned | search range |',
              '|---|---|---|---|---|']
    for c, r in report.items():
        for name, p in r['parameters'].items():
            lines.append(f'| {label[c]} | `{name}` | {p["start"]:.4g} | {p["tuned"]:.4g}'
                         f'{" (bound)" if p["at_bound"] else ""} | {p["lower"]:g} to {p["upper"]:g} |')
    lines += ['', '## Per scenario, other noise: force RMSE / largest off-axis force error [N], start -> tuned', '',
              '| scenario | ' + ' | '.join(label[c] for c in report) + ' |', '|---|' + '---|' * len(report)]
    for n in names:
        cells = []
        for c, r in report.items():
            f0, _, p0, _ = r['start']['analysis']['per_scenario'][n]
            f1, _, p1, _ = r['tuned']['analysis']['per_scenario'][n]
            cells.append(f'{f0:.2f} / {p0:.2f} -> {f1:.2f} / {p1:.2f}')
        lines.append(f'| {n} | ' + ' | '.join(cells) + ' |')
    Path(path).write_text('\n'.join(lines) + '\n')


if __name__ == '__main__':
    os.environ.setdefault('OMP_NUM_THREADS', '1')
    main()
