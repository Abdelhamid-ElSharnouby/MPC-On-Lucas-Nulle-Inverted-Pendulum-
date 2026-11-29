"""Implementation check, step 1: does the MPC on the F28335 compute the command it was designed to?

Why: in the 0 -> 100 mm step no constraint is active, yet M2 (V1+) holds about 2x worse than the
equal-weight LQR L2. The project rule says an MPC loss that theory cannot explain must be checked
for implementation errors before it is reported.

Method: every build logs BOTH commands from the same observer state at the same instant:
the controller that drives the cart and the other one running in the background
(aLQR and aMPC scope channels). Unconstrained, the V1+ MPC should be LQR-equivalent, so
    (1) theory:   first-move gain of the unconstrained MPC (Np 20, Nc 5 blocking, terminal cost,
                  Ts 10 ms) vs the continuous LQR gain with the same weights;
    (2) hardware: aMPC vs aLQR sample by sample, where the two gain vectors are (near) proportional:
                  - L2 build: aLQR = L2 (driving), aMPC = V1+ q2000 (background)
                  - M1 build: aMPC = M1 q1000 (driving), aLQR = L1 q1000 (background)
                  A wrong gain, sign, reference or terminal cost would give a wrong slope or a
                  poor correlation.
    The M2 build (aMPC = V1+ q2000 vs aLQR = L1 q1000) is printed but is NOT a valid test:
    the gain vectors are not proportional (ratios 1.18-1.42 per state) and the terms partly
    cancel in balancing, so the slope between the two laws is not interpretable.

Samples used: Balance on and qpIter <= 1.
Run from the repo root:  python analysis/check_mpc_command.py
"""
import glob
import os
import numpy as np
from lnsim import MPC, lqr_c
from lnload import load

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data')


def files(pattern):
    return sorted(glob.glob(os.path.join(ROOT, pattern)))


def compare(paths):
    a, b = [], []
    for p in paths:
        d = load(p)
        on = (d['Balance'] > 50) & (d['qpIter'] <= 1)
        a.append(d['aLQR'][on]); b.append(d['aMPC'][on])
    a = np.concatenate(a); b = np.concatenate(b)
    slope = np.polyfit(a, b, 1)[0]
    corr = np.corrcoef(a, b)[0, 1]
    rms_diff = np.sqrt(np.mean((b - a) ** 2)) / 100     # channels are in 0.01 m/s^2
    return len(a), slope, corr, rms_diff


def main():
    K1, K2 = lqr_c([1000, 0, 1000]), lqr_c([2000, 0, 1000])
    Km2 = MPC([2000, 0, 1000], vLim=np.inf, xLim=np.inf).gain()
    Km1 = MPC([1000, 0, 1000], vLim=np.inf, xLim=np.inf).gain()
    np.set_printoptions(precision=3, suppress=True)
    print('Theory (u = -K e, e = [x - r, xdot, phi, phidot])')
    print('  K L1 (continuous LQR, q1000)   ', K1)
    print('  K L2 (continuous LQR, q2000)   ', K2)
    print('  K V1+ MPC (unconstrained, q2000)', Km2, ' ratio to L2', Km2 / K2)
    print('  K M1 MPC  (unconstrained, q1000)', Km1, ' ratio to L1', Km1 / K1)
    print('\nHardware (same state, same instant)')
    cases = [
        ('L2 build, test B 0->100 (28 Nov)', files('2026-11-28/L2_B_0p100_r*.csv'), 'aMPC(V1+) vs aLQR(L2)', Km2 / K2),
        ('M1 build, test A (24 Nov)', files('2026-11-24/M1_A_p30_r*.csv'), 'aMPC(M1) vs aLQR(L1)', Km1 / K1),
        ('M2 build, test B 0->100 (25+28 Nov) [NOT a valid test]', files('2026-11-2[58]/M2_B_0p100_r*.csv'),
         'aMPC(V1+) vs aLQR(L1)', Km2 / K1),
    ]
    for name, paths, what, ratio in cases:
        if not paths:
            print(f'  {name}: no files found'); continue
        n, s, c, rd = compare(paths)
        print(f'  {name}: {what}: n={n}  slope {s:.3f}  corr {c:.3f}  rms diff {rd:.2f} m/s^2'
              f'  (theory gain ratios {ratio.min():.2f}-{ratio.max():.2f})')


if __name__ == '__main__':
    main()
