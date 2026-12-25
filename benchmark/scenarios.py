"""UR5 benchmark scenarios: a joint motion of the arm and an external wrench at the tool, both functions of time.

Times are seconds since the start of the scenario. The wrench is applied in MuJoCo at the ur_arm_tool0 body, in world
axes; the ground truth is what MuJoCo applied, in the tool0 axes.
"""
import math

import numpy as np

HOME = np.array([0.0, -1.5708, 1.5708, 3.1416, -1.5708, 0.0])  # config/ur5/initial_pose.yaml
PHASE = np.array([0.0, 0.5, 1.0, 1.5, 2.0, 2.5])                 # per joint, as the MPC joint-target example
MOTION_START = 2.0                                               # [s] of rest first
MOTION_RAMP = 1.0                                                # [s] amplitude fade-in


def _smooth(x):
    x = min(max(x, 0.0), 1.0)
    return x * x * (3.0 - 2.0 * x)


def _smooth_rate(x, duration):
    if x <= 0.0 or x >= 1.0:
        return 0.0
    return 6.0 * x * (1.0 - x) / duration


class Motion:
    """q(t) = HOME + s(t) a sin(2 pi f (t - MOTION_START) + PHASE), s fading in over MOTION_RAMP."""

    def __init__(self, name, amplitude, frequency, description):
        self.name = name
        self.amplitude = amplitude
        self.frequency = frequency
        self.description = description

    def __call__(self, t):
        if self.amplitude == 0.0 or t < MOTION_START:
            return HOME.copy(), np.zeros(6)
        x = (t - MOTION_START) / MOTION_RAMP
        s, ds = _smooth(x), _smooth_rate(x, MOTION_RAMP)
        w = 2.0 * math.pi * self.frequency
        angle = w * (t - MOTION_START) + PHASE
        q = HOME + s * self.amplitude * np.sin(angle)
        v = s * self.amplitude * w * np.cos(angle) + ds * self.amplitude * np.sin(angle)
        return q, v


class SinesMotion(Motion):
    """q(t) = HOME + s(t) sum_k a_k sin(2 pi f_k (t - MOTION_START) + phi_k) per joint, s fading in over ramp."""

    def __init__(self, name, amplitude, frequency, phase, ramp, description):
        super().__init__(name, np.asarray(amplitude), np.asarray(frequency), description)
        self.phase = np.asarray(phase)
        self.ramp = ramp

    def __call__(self, t):
        if t < MOTION_START:
            return HOME.copy(), np.zeros(6)
        x = (t - MOTION_START) / self.ramp
        s, ds = _smooth(x), _smooth_rate(x, self.ramp)
        w = 2.0 * math.pi * self.frequency
        angle = w * (t - MOTION_START) + self.phase
        shape = (self.amplitude * np.sin(angle)).sum(axis=1)
        return HOME + s * shape, s * (self.amplitude * w * np.cos(angle)).sum(axis=1) + ds * shape


MOTIONS = {
    'hold': Motion('hold', 0.0, 0.0, 'holds the home pose'),
    'slow': Motion('slow', 0.25, 0.15, 'all joints 0.25 rad at 0.15 Hz (up to 0.24 rad/s)'),
    'fast': Motion('fast', 0.4, 0.5, 'all joints 0.4 rad at 0.5 Hz (up to 1.26 rad/s)'),
    'reversal': Motion('reversal', 0.05, 0.5, 'all joints 0.05 rad at 0.5 Hz: slow reversals (up to 0.16 rad/s)'),
    # Excitation of the dynamics model check (compare_model_torque.py): three sines per joint, 0.09 to 0.91 Hz.
    'excite': SinesMotion('excite',
                          [[0.25, 0.12, 0.06], [0.20, 0.10, 0.05], [0.25, 0.12, 0.06], [0.25, 0.12, 0.06],
                           [0.25, 0.12, 0.06], [0.25, 0.12, 0.06]],
                          [[0.11, 0.37, 0.83], [0.13, 0.41, 0.71], [0.09, 0.33, 0.89], [0.15, 0.43, 0.77],
                           [0.12, 0.47, 0.91], [0.17, 0.39, 0.67]],
                          [[0.0, 1.0, 2.0], [0.7, 2.1, 0.4], [1.4, 0.3, 2.6], [2.1, 1.7, 0.9], [2.8, 0.9, 1.3],
                           [3.5, 2.6, 0.2]], 2.0,
                          'three sines per joint, 0.09 to 0.91 Hz, up to 0.43 rad (0.35 rad on the shoulder lift)'),
}


class Wrench:
    """A piecewise wrench [fx fy fz tx ty tz] in world axes [N, N m]; `events` are (start, end, label) for metrics."""

    def __init__(self, name, function, end, events, description):
        self.name = name
        self.function = function
        self.end = end
        self.events = events
        self.description = description

    def __call__(self, t):
        return np.asarray(self.function(t), dtype=float)


def _box(t, start, end):
    return 1.0 if start <= t < end else 0.0


def _steps(t):
    return [20.0 * _box(t, 4.0, 6.0), -15.0 * _box(t, 7.0, 9.0), -20.0 * _box(t, 10.0, 12.0),
            0.0, 0.0, 2.0 * _box(t, 13.0, 15.0)]


RAMP_DIRECTION = np.array([0.6, -0.48, -0.64])  # unit


def _ramp(t):
    if t < 4.0:
        m = 0.0
    elif t < 7.0:
        m = 25.0 * (t - 4.0) / 3.0
    elif t < 9.0:
        m = 25.0
    elif t < 12.0:
        m = 25.0 * (12.0 - t) / 3.0
    else:
        m = 0.0
    f = m * RAMP_DIRECTION
    return [f[0], f[1], f[2], 0.0, 0.0, 0.0]


SINES = [(4.0, 8.0, 0.5), (8.5, 11.5, 2.0), (12.0, 14.0, 5.0), (14.5, 16.0, 10.0)]  # (start, end, Hz)


def _sines(t):
    for start, end, frequency in SINES:
        if start <= t < end:
            return [10.0 * math.sin(2.0 * math.pi * frequency * (t - start)), 0.0, 0.0, 0.0, 0.0, 0.0]
    return [0.0] * 6


PULSES = [(4.5, 0.05), (6.0, 0.05), (7.5, 0.03), (9.0, 0.1)]  # (start, width)


def _pulses(t):
    return [30.0 * max(_box(t, s, s + w) for s, w in PULSES), 0.0, 0.0, 0.0, 0.0, 0.0]


def _make_arbitrary(seed=7, duration=24.0, dt=0.001):
    """A deliberately ugly wrench, in world axes: per axis a sum of random jumps, piecewise-linear segments with kinks, a square
    wave, a sawtooth burst, a chirp and zero-order-held noise, between quiet starts and ends. Deterministic (seed)."""
    rng = np.random.default_rng(seed)
    t = np.arange(0.0, duration, dt)
    table = np.zeros((t.size, 6))
    for axis in range(6):
        scale = 18.0 if axis < 3 else 1.8
        w = np.zeros(t.size)
        jumps = np.sort(rng.uniform(2.0, duration - 2.0, 7))
        levels = rng.uniform(-0.6, 0.6, jumps.size)
        for jump, level in zip(jumps, levels):
            w += level * (t >= jump)
        w -= np.where(t >= jumps[-1], levels.sum(), 0.0)   # back to zero after the last jump
        knots = np.sort(rng.uniform(2.0, duration - 2.0, 9))
        w += np.interp(t, np.concatenate([[0.0], knots, [duration]]),
                       np.concatenate([[0.0], rng.uniform(-0.5, 0.5, knots.size), [0.0]]))
        start = rng.uniform(3.0, duration - 8.0)
        period = rng.uniform(0.3, 1.2)
        on = (t >= start) & (t < start + 3.0 * period)
        w += 0.35 * on * np.sign(np.sin(2.0 * math.pi * (t - start) / period))
        start = rng.uniform(3.0, duration - 6.0)
        on = (t >= start) & (t < start + 2.0)
        w += 0.3 * on * (((t - start) * rng.uniform(1.5, 4.0)) % 1.0 - 0.5)
        start = rng.uniform(3.0, duration - 6.0)
        on = (t >= start) & (t < start + 3.0)
        f0, f1 = 0.5, rng.uniform(6.0, 12.0)
        tau = np.clip(t - start, 0.0, 3.0)
        w += 0.25 * on * np.sin(2.0 * math.pi * (f0 * tau + 0.5 * (f1 - f0) / 3.0 * tau * tau))
        hold = int(0.02 / dt)
        noise = np.repeat(rng.normal(0.0, 0.08, t.size // hold + 1), hold)[:t.size]
        w += noise * ((t >= 2.0) & (t < duration - 2.0))
        w[(t < 2.0) | (t >= duration - 2.0)] = 0.0
        table[:, axis] = scale * w
    return t, table


_ARBITRARY_T, _ARBITRARY = _make_arbitrary()


def _arbitrary(t):
    i = int(t / (_ARBITRARY_T[1] - _ARBITRARY_T[0]))
    return _ARBITRARY[i] if 0 <= i < _ARBITRARY.shape[0] else np.zeros(6)


WRENCHES = {
    'none': Wrench('none', lambda t: [0.0] * 6, 10.0, [], 'no external wrench'),
    'none_long': Wrench('none_long', lambda t: [0.0] * 6, 40.0, [], 'no external wrench, 40 s'),
    'steps': Wrench('steps', _steps, 16.0,
                    [(4.0, 6.0, '+20 N x'), (7.0, 9.0, '-15 N y'), (10.0, 12.0, '-20 N z'), (13.0, 15.0, '+2 N m z')],
                    'world-axis steps: +20 N x, -15 N y, -20 N z, then +2 N m about z, 2 s each'),
    'ramp': Wrench('ramp', _ramp, 13.0, [(4.0, 12.0, 'ramp')],
                   '0 to 25 N along (0.6, -0.48, -0.64) in 3 s, 2 s hold, back to 0 in 3 s'),
    'sines': Wrench('sines', _sines, 17.0, [(s, e, f'{f:g} Hz') for s, e, f in SINES],
                    '10 N along world x at 0.5, 2, 5 and 10 Hz'),
    'pulses': Wrench('pulses', _pulses, 10.5, [(s, s + w, f'{1000 * w:.0f} ms') for s, w in PULSES],
                     '30 N along world x for 50, 50, 30 and 100 ms: impacts'),
    'arbitrary': Wrench('arbitrary', _arbitrary, 25.0, [(2.0, 22.0, 'arbitrary')],
                        'seeded non-smooth wrench on all six world axes: jumps, kinks, square, sawtooth, chirp, held '
                        'noise (up to ~25 N, ~2.5 N m)'),
}

# name: (motion, wrench)
SCENARIOS = {
    'hold_steps': ('hold', 'steps'),
    'hold_ramp': ('hold', 'ramp'),
    'hold_sines': ('hold', 'sines'),
    'hold_pulses': ('hold', 'pulses'),
    'slow_free': ('slow', 'none'),
    'fast_free': ('fast', 'none'),
    'reversal_free': ('reversal', 'none'),
    'slow_steps': ('slow', 'steps'),
    'fast_sines': ('fast', 'sines'),
    'hold_arbitrary': ('hold', 'arbitrary'),
    'slow_arbitrary': ('slow', 'arbitrary'),
}

# The dynamics model check (compare_model_torque.py): recorded when named, not scored by analyze_ur5_benchmark.py.
MODEL_SCENARIOS = {
    'excite_free': ('excite', 'none_long'),
}


def scenario(name):
    motion, wrench = {**SCENARIOS, **MODEL_SCENARIOS}[name]
    return MOTIONS[motion], WRENCHES[wrench]
