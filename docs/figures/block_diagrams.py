#!/usr/bin/env python3
r"""Block diagrams of the estimators: the signal flow of each, in the notation of docs/math.

    python3 docs/figures/block_diagrams.py [--out docs/figures] [--png DIR]

Writes momentum_model.svg (part 1), momentum_observer.svg (part 2), momentum_dkf.svg (part 3),
momentum_wrench_kf.svg (part 4) and multiple_model.svg (part 6); --png also writes PNG copies into DIR, for review.
The Kalman filters are drawn as their continuous-time equivalent: integrators 1/s for the prediction and gains on the
innovation; the code runs the discrete recursion of part 3. The text is set in CMU Serif, which must be installed, and
the math in Computer Modern (matplotlib's mathtext 'cm'), as LaTeX sets them.
"""
import argparse
import logging
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Circle, FancyArrowPatch, Rectangle  # noqa: E402

logging.getLogger('matplotlib.font_manager').setLevel(logging.ERROR)  # CMU Serif Roman is registered as weight 500
INK = '#191919'
MUTED = '#6b6b6b'
WHITE = '#ffffff'
# The estimator colors of the benchmark figures, as tints of the blocks that hold the estimator's state.
TINT = {'observer': '#e3eefb', 'dkf': '#fde9de', 'wkf': '#d9f4ed', 'imm': '#fdf1cf'}
R = 0.17  # summing junction radius
INTEGRATOR = r'$\frac{1}{s}$'
plt.rcParams.update({'font.family': 'CMU Serif', 'mathtext.fontset': 'cm', 'font.size': 13,
                     'svg.fonttype': 'path', 'svg.hashsalt': 'block_diagrams'})


class Diagram:
    """Blocks, summing junctions and wires in data units (1 unit = `scale` inches)."""

    def __init__(self, width, height, scale=0.62):
        self.fig = plt.figure(figsize=(width * scale, height * scale), facecolor=WHITE)
        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.set_xlim(0, width)
        self.ax.set_ylim(0, height)
        self.ax.axis('off')

    def block(self, x, y, w, h, text, fs=13, tint=None):
        self.ax.add_patch(Rectangle((x - w / 2, y - h / 2), w, h, fc=tint or WHITE, ec=INK, lw=1.2, zorder=3))
        self.ax.text(x, y, text, ha='center', va='center', fontsize=fs, color=INK, zorder=4, linespacing=1.5)
        return dict(l=(x - w / 2, y), r=(x + w / 2, y), t=(x, y + h / 2), b=(x, y - h / 2))

    def junction(self, x, y, signs):
        """A summing junction; signs = {side: '+' or '-'} for the inputs from the sides l, r, t, b."""
        self.ax.add_patch(Circle((x, y), R, fc=WHITE, ec=INK, lw=1.2, zorder=3))
        at = {'l': (x - R - 0.13, y + 0.2), 'r': (x + R + 0.13, y + 0.2), 't': (x + 0.22, y + R + 0.13),
              'b': (x + 0.22, y - R - 0.13)}
        for side, sign in signs.items():
            self.ax.text(*at[side], '$-$' if sign == '-' else '$+$', ha='center', va='center', fontsize=12,
                         color=INK, zorder=4)
        return dict(l=(x - R, y), r=(x + R, y), t=(x, y + R), b=(x, y - R))

    def wire(self, *points, arrow=True):
        """A polyline through the points, with an arrowhead at the last one."""
        xs, ys = zip(*points)
        if len(points) > 2:
            self.ax.add_line(Line2D(xs[:-1], ys[:-1], color=INK, lw=1.2, zorder=2, solid_capstyle='butt'))
        self.ax.add_patch(FancyArrowPatch(points[-2], points[-1], arrowstyle='-|>' if arrow else '-',
                                          mutation_scale=13, color=INK, lw=1.2, shrinkA=0, shrinkB=0, zorder=2))

    def lines(self, x, y, rows, gap=0.62, fs=12):
        """Text rows centered at (x, y), gap apart: for blocks whose math is taller than a line."""
        for k, row in enumerate(rows):
            self.text(x, y + (0.5 * (len(rows) - 1) - k) * gap, row, fs=fs)

    def dot(self, x, y):
        self.ax.add_patch(Circle((x, y), 0.06, fc=INK, ec=INK, zorder=5))

    def text(self, x, y, s, ha='center', va='center', fs=13, color=INK):
        self.ax.text(x, y, s, ha=ha, va=va, fontsize=fs, color=color, zorder=4, linespacing=1.5)

    def group(self, x0, y0, x1, y1, title):
        self.ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc='none', ec=MUTED, lw=1.0, ls=(0, (4, 3)),
                                    zorder=1))
        self.text(x0 + 0.12, y1 - 0.12, title, ha='left', va='top', fs=11, color=MUTED)

    def save(self, path, png):
        self.fig.savefig(path, facecolor=WHITE)
        if png:
            self.fig.savefig(Path(png) / (Path(path).stem + '.png'), dpi=110, facecolor=WHITE)
        plt.close(self.fig)


def momentum_model(path, png):
    """Part 1: the measured momentum, the known input and the Jacobian every estimator reads."""
    d = Diagram(18.0, 6.2)
    arm = d.block(1.5, 3.1, 2.2, 2.8, 'arm\n(MuJoCo or\nhardware)')
    d.wire((1.5, 5.7), arm['t'])
    d.text(1.7, 5.4, 'contact wrench $W$', ha='left', fs=12)
    d.text(1.5, 1.25, r'$\dot p = \tau_m - \beta + \tau_{ext}$', fs=12)
    lowpass = d.block(4.6, 3.1, 1.9, 1.0, r'$\frac{1}{1 + T_c\,s}$', fs=16)
    d.text(4.6, 2.35, 'velocity filter', fs=11, color=MUTED)
    model = d.block(8.3, 3.1, 3.0, 3.0, 'rigid-body model\n(Pinocchio)\n'
                    r'$M(q),\ C(q,\bar v),\ g(q)$' '\n' r'$\tau_f(q,\bar v),\ J(q),\ R_e(q)$')
    d.wire((2.6, 3.1), lowpass['l'])
    d.text(3.05, 3.32, r'$\dot q$')
    d.wire(lowpass['r'], (6.8, 3.1))
    d.text(6.2, 3.32, r'$\bar v$')
    d.wire((2.6, 4.1), (6.8, 4.1))
    d.text(3.05, 4.32, '$q$')
    # Outputs: the measured momentum, the Jacobian, and the known input u = tau_m - beta.
    d.wire((9.8, 4.1), (14.6, 4.1))
    d.text(11.4, 4.35, r'$y = M(q)\,\bar v$')
    d.wire((9.8, 3.1), (14.6, 3.1))
    d.text(11.4, 3.35, r'$J_W = \mathrm{blkdiag}(R_e, R_e)\,J$')
    u = d.junction(13.2, 2.1, {'l': '-', 'b': '+'})
    d.wire((9.8, 2.1), u['l'])
    d.text(11.2, 2.35, r'$\beta = g - C^T\bar v + \tau_f$')
    d.wire((2.6, 2.1), (3.2, 2.1), (3.2, 0.6), (13.2, 0.6), u['b'])
    d.text(3.05, 2.32, r'$\tau_m$')
    d.text(8.3, 0.85, r'motor torque $\tau_m$ (effort $-$ torqueBias)', fs=11, color=MUTED)
    d.wire(u['r'], (14.6, 2.1))
    d.text(13.95, 2.35, '$u$')
    est = d.block(15.6, 3.1, 2.0, 3.0, 'estimator\n(parts 2–6)')
    d.wire(est['r'], (17.8, 3.1))
    d.text(17.2, 3.38, r'$\hat W$')
    d.save(path, png)


def momentum_observer(path, png):
    """Part 2: the residual r = K_O (y - iota), iota the integral of u + r, then the wrench by damped WLS."""
    d = Diagram(14.6, 4.9)
    d.group(1.55, 0.2, 9.3, 4.45, 'residual')
    d.wire((0.3, 3.4), (5.6 - R, 3.4))
    d.text(0.55, 3.62, '$y$')
    d.wire((0.3, 1.6), (2.2 - R, 1.6))
    d.text(0.55, 1.82, '$u$')
    s1 = d.junction(2.2, 1.6, {'l': '+', 'b': '+'})
    integral = d.block(3.8, 1.6, 1.1, 0.8, INTEGRATOR, fs=17, tint=TINT['observer'])
    d.text(3.8, 0.95, r'$\iota(t_0) = y(t_0)$', fs=11)
    d.wire(s1['r'], integral['l'])
    s2 = d.junction(5.6, 3.4, {'l': '+', 'b': '-'})
    d.wire(integral['r'], (5.6, 1.6), s2['b'])
    d.text(4.95, 1.82, r'$\iota$')
    gain = d.block(7.2, 3.4, 1.1, 0.8, '$K_O$')
    d.wire(s2['r'], gain['l'])
    d.dot(8.7, 3.4)
    d.wire(gain['r'], (8.7, 3.4), arrow=False)
    d.wire((8.7, 3.4), (8.7, 0.5), (2.2, 0.5), s1['b'])
    d.text(8.55, 2.0, r'$r = \hat\tau_{ext}$', ha='right')
    wls = d.block(11.0, 3.4, 1.3, 0.8, r'$\mathcal{A}$')
    d.wire((8.7, 3.4), wls['l'])
    d.text(11.0, 2.65, r'$\mathcal{A} = (J\Sigma_\tau^{-1}J^T + \lambda^2 I_6)^{-1}J\Sigma_\tau^{-1}$', fs=11)
    d.text(11.0, 2.2, 'damped weighted least squares', fs=11, color=MUTED)
    d.wire(wls['r'], (14.3, 3.4))
    d.text(13.9, 3.65, r'$\hat W$')
    d.text(11.9, 1.0, r'$\dot r = K_O\,(\tau_{ext} - r)$', fs=12)
    d.save(path, png)


def kalman_filter(path, png, wrench):
    """Parts 3 and 4: the momentum p and the disturbance (d, or the wrench F through G = J_W^T) of the filter."""
    tint = TINT['wkf' if wrench else 'dkf']
    state, gain, noise = (r'\hat F', 'K_F', 'S_F') if wrench else (r'\hat d', 'K_d', 'S_d')
    d = Diagram(16.6, 6.6)
    d.wire((0.3, 4.9), (2.6 - R, 4.9))
    d.text(0.55, 5.12, '$u$')
    p1 = d.junction(2.6, 4.9, {'l': '+', 'b': '+'})
    p2 = d.junction(4.0, 4.9, {'l': '+', 'b': '+'})
    d.wire(p1['r'], p2['l'])
    momentum = d.block(5.7, 4.9, 1.1, 0.8, INTEGRATOR, fs=17, tint=tint)
    d.wire(p2['r'], momentum['l'])
    e = d.junction(8.3, 4.9, {'l': '-', 't': '+'})
    d.wire(momentum['r'], e['l'])
    d.text(7.1, 5.12, r'$\hat p$')
    d.wire((8.3, 6.3), e['t'])
    d.text(8.5, 6.1, '$y$', ha='left')
    d.wire(e['r'], (9.4, 4.9), (9.4, 1.6), (8.0, 1.6))  # the innovation, down to the disturbance gain
    d.text(9.05, 5.12, '$e$')
    d.dot(9.4, 3.3)
    kp = d.block(7.4, 3.3, 1.1, 0.8, '$K_p$')
    d.wire((9.4, 3.3), kp['r'])
    d.wire(kp['l'], (4.0, 3.3), p2['b'])
    kd = d.block(7.4, 1.6, 1.1, 0.8, f'${gain}$')
    disturbance = d.block(5.7, 1.6, 1.1, 0.8, INTEGRATOR, fs=17, tint=tint)
    d.wire(kd['l'], disturbance['r'])
    d.dot(4.6, 1.6)
    if wrench:
        g = d.block(2.6, 2.8, 1.3, 0.8, r'$J_W(q)^T$')
        d.wire(disturbance['l'], (2.6, 1.6), g['b'])
        d.wire(g['t'], p1['b'])
        d.text(3.05, 1.82, f'${state}$')
        d.text(2.45, 3.85, r'$J_W^T\hat F$', ha='right', fs=12)
    else:
        d.wire(disturbance['l'], (2.6, 1.6), p1['b'])
        d.text(3.25, 1.82, f'${state}$')
        d.text(2.75, 3.3, r'$G = I_n$', ha='left', fs=12)
    d.text(10.0, 4.1, f'gains $[K_p;\\ {gain}] = P^-H^TS^{{-1}}$ of the\ncovariance recursion '
           f'($S_p$, ${noise}$, $R$)', ha='left', fs=12)
    # Outputs.
    if wrench:
        rotate = d.block(12.6, 0.5, 3.4, 0.7, r'$T = \mathrm{blkdiag}(R_e^T,\ R_e^T)$', fs=12)
        d.wire((4.6, 1.6), (4.6, 0.5), rotate['l'])
        d.wire(rotate['r'], (16.3, 0.5))
        d.text(15.75, 0.75, r'$\hat W$')
        d.dot(10.4, 0.5)
        torque = d.block(12.6, 1.7, 3.4, 0.7, r'$J_W^T$')
        d.wire((10.4, 0.5), (10.4, 1.7), torque['l'])
        d.wire(torque['r'], (16.3, 1.7))
        d.text(15.75, 1.95, r'$\hat\tau_{ext}$')
    else:
        wls = d.block(12.6, 0.5, 1.2, 0.7, r'$\mathcal{A}$')
        d.wire((4.6, 1.6), (4.6, 0.5), wls['l'])
        d.wire(wls['r'], (16.3, 0.5))
        d.text(15.75, 0.75, r'$\hat W$')
        d.text(8.6, 0.75, r'$\hat d = \hat\tau_{ext}$', fs=12)
    d.save(path, png)


def multiple_model(path, png, models):
    """Part 6: the IMM of the wrench filters; models = [(name, prior), ...], the hold model first."""
    gap = 2.0
    top = 1.4 + gap * (len(models) - 1)
    rows = [top - gap * j for j in range(len(models))]
    height = top + 2.4
    d = Diagram(17.6, height)
    span = (rows[-1] - 0.75, rows[0] + 0.75)
    middle = 0.5 * (span[0] + span[1])
    mixing = d.block(2.0, middle, 2.6, span[1] - span[0], '')
    d.lines(2.0, middle, ['mixing', r'$\bar c_j = \sum_i \pi_{ij}\,\mu_i$', r'$\mu_{i|j} = \pi_{ij}\,\mu_i/\bar c_j$',
                          r'$\hat z_{0j},\ P_{0j}$'], gap=0.68)
    combine = d.block(14.0, middle, 3.0, span[1] - span[0], '')
    d.lines(14.0, middle, ['model probabilities', r'$\mu_j \propto \Lambda_j\,\bar c_j$', '', 'combination',
                           r'$\hat F = \sum_j \mu_j\,\hat F_j$'], gap=0.6)
    for j, (y, (name, prior)) in enumerate(zip(rows, models)):
        f = d.block(7.65, y, 5.3, 1.1, f'{name}\n{prior}', fs=12, tint=TINT['imm'])
        d.wire((mixing['r'][0], y), f['l'])
        d.wire(f['r'], (combine['l'][0], y))
        d.wire((7.65, y - 1.05), f['b'])
        d.text(7.5, y - 0.85, r'$u,\ y,\ J_W$', ha='right', fs=11)
        if j == 0:
            d.text(4.15, y + 0.25, r'$\hat z_{0j},\ P_{0j}$', fs=12)
            d.text(11.4, y + 0.25, r'$\hat z_j,\ P_j,\ \Lambda_j$', fs=12)
    # The probabilities and the filters' estimates, one update later, to the mixing.
    fb = span[1] + 1.0
    delay = d.block(8.0, fb, 1.0, 0.7, '$z^{-1}$')
    d.wire(combine['t'], (14.0, fb), delay['r'])
    d.wire(delay['l'], (2.0, fb), mixing['t'])
    d.text(11.0, fb + 0.25, r'$\mu_j,\ \hat z_j,\ P_j$', fs=12)
    d.wire(combine['r'], (17.3, middle))
    d.text(16.45, middle + 0.28, r'$\hat W = T\hat F$', fs=12)
    d.save(path, png)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--out', type=Path, default=Path(__file__).resolve().parent)
    parser.add_argument('--png', type=Path, default=None)
    args = parser.parse_args()
    font_manager.findfont('CMU Serif', fallback_to_default=False)  # raises if the font is not installed
    if args.png:
        args.png.mkdir(parents=True, exist_ok=True)
    momentum_model(args.out / 'momentum_model.svg', args.png)
    momentum_observer(args.out / 'momentum_observer.svg', args.png)
    kalman_filter(args.out / 'momentum_dkf.svg', args.png, wrench=False)
    kalman_filter(args.out / 'momentum_wrench_kf.svg', args.png, wrench=True)
    multiple_model(args.out / 'multiple_model.svg', args.png, [
        ('hold KF', r'$S_F^{hold} = \mathrm{blkdiag}(s_f I_3,\ s_\tau I_3)$'),
        ('step KF', r'$S_F^{step} = \omega_s^4\,h\,(J_W R^{-1} J_W^T + \delta I_6)^{-1}$'),
    ])


if __name__ == '__main__':
    main()
