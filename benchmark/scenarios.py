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


MOTIONS = {
    'hold': Motion('hold', 0.0, 0.0, 'holds the home pose'),
    'slow': Motion('slow', 0.25, 0.15, 'all joints 0.25 rad at 0.15 Hz (up to 0.24 rad/s)'),
    'fast': Motion('fast', 0.4, 0.5, 'all joints 0.4 rad at 0.5 Hz (up to 1.26 rad/s)'),
    'reversal': Motion('reversal', 0.05, 0.5, 'all joints 0.05 rad at 0.5 Hz: slow reversals (up to 0.16 rad/s)'),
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


WRENCHES = {
    'none': Wrench('none', lambda t: [0.0] * 6, 10.0, [], 'no external wrench'),
    'steps': Wrench('steps', _steps, 16.0,
                    [(4.0, 6.0, '+20 N x'), (7.0, 9.0, '-15 N y'), (10.0, 12.0, '-20 N z'), (13.0, 15.0, '+2 N m z')],
                    'world-axis steps: +20 N x, -15 N y, -20 N z, then +2 N m about z, 2 s each'),
    'ramp': Wrench('ramp', _ramp, 13.0, [(4.0, 12.0, 'ramp')],
                   '0 to 25 N along (0.6, -0.48, -0.64) in 3 s, 2 s hold, back to 0 in 3 s'),
    'sines': Wrench('sines', _sines, 17.0, [(s, e, f'{f:g} Hz') for s, e, f in SINES],
                    '10 N along world x at 0.5, 2, 5 and 10 Hz'),
    'pulses': Wrench('pulses', _pulses, 10.5, [(s, s + w, f'{1000 * w:.0f} ms') for s, w in PULSES],
                     '30 N along world x for 50, 50, 30 and 100 ms: impacts'),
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
}


def scenario(name):
    motion, wrench = SCENARIOS[name]
    return MOTIONS[motion], WRENCHES[wrench]
