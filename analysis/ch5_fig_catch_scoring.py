"""Figure for the scoring rules of Chapter 5: how a swing-up catch is classified and scored.
Left: M3 catch, held. Right: L2 catch, dropped (one of the three drops added by the correction of 27 Dec).
Put this file into <MPC repo>/analysis/ (next to ch4_style.py and lnload.py) and run it there."""
import os

import numpy as np

import ch4_style as s
from lnload import load

# ---- settings (scoring rules, see test_c_counts.py) ----
RUNS = [('data/2026-12-07/M3_C_catch_r36.csv', 0, 'M3, held'),        # file, catch number in the file, title
        ('data/2026-12-02/L2_C_catch_r29.csv', 0, 'L2, dropped')]
OMEGA, XI_MAX, V_MAX = 6.68, 1.9, 0.2      # 1/s, rad/s, m/s
T, HOLD, X_DROP = 0.025, 1.5, 150          # s, s, mm
OUT = 'ch5_catch_scoring.pdf'
# --------------------------------------------------------

fig, ax = s.figure(10.5, 2, 2, sharey='row')
for c, (path, number, title) in enumerate(RUNS):
    d = load(os.path.join(s.REPO, path), ['Time', 'Balance', 'Phi', 'Pos'])
    on = d['Balance'] > 50
    i = [k for k in range(1, len(on)) if on[k] and not on[k-1]][number]       # first sample with Balance on
    j = i
    while j < len(on) and on[j]:
        j += 1
    t, phi, x = d['Time'] - d['Time'][i], d['Phi'], d['Pos']
    rate = (phi[i+1] - phi[i-1])/(2*T)                                       # deg/s, window around the catch
    xi, v = np.radians(rate) + OMEGA*np.radians(phi[i]), (x[i] - x[i-1])/1000/T
    ok = abs(xi) < XI_MAX and abs(v) < V_MAX
    print(f'{path}: phi {phi[i]:.0f} deg, phi_dot {rate:.0f} deg/s, xi {xi:+.2f} rad/s, v {v:+.2f} m/s, '
          f'recoverable {ok}, Balance on for {(j-i)*T:.2f} s' + ('' if j < len(on) else ' (to the end of the file)'))

    a, near = ax[0, c], np.abs(t) < 0.1551
    a.axvspan(-T, T, color=s.PALE, lw=0)
    a.plot(t[near], phi[near], color=s.GREY, lw=0.9, marker='o', ms=4)
    a.plot(t[[i-1, i+1]], phi[[i-1, i+1]], color=s.BLUE, lw=1.8, marker='o', ms=5)
    a.axvline(0, color=s.RED, lw=1, ls='--')
    a.set(title=title, xlim=(-0.155, 0.155), xticks=[-0.1, -0.05, 0, 0.05, 0.1], ylim=(-32, 32), yticks=[-30, -15, 0, 15, 30])
    a.text(0.98 if phi[i] > 0 else 0.02, 0.95, rf'$\xi = {xi:+.2f}$ rad/s'.replace('-', '−'),
           transform=a.transAxes, ha='right' if phi[i] > 0 else 'left', va='top', color=s.BLUE)

    b, show = ax[1, c], (t > -0.3) & (t < 2.0)
    end = min(j, len(on) - 1)
    b.plot(t[show], x[show], color=s.GREY, lw=1.0)
    k = np.arange(i, end + 1); k = k[t[k] < 2.0]
    b.plot(t[k], x[k], color=s.BLUE, lw=1.8)
    for y in (-X_DROP, X_DROP):
        b.axhline(y, color=s.RED, lw=0.9, ls=':')
    b.axvline(0, color=s.RED, lw=1, ls='--')
    b.axvline(HOLD, color=s.GREY, lw=1, ls='--')
    if j < len(on) and t[j] < 2.0:
        b.plot(t[j], x[j], 'x', color=s.RED, ms=7, mew=1.8)
        b.annotate(f'drop, {t[j]:.3f} s', xy=(t[j], x[j]), xytext=(0.62, -112), color=s.RED, va='center',
                   arrowprops=dict(arrowstyle='-', color=s.RED, lw=0.7, shrinkB=5))
    b.text(HOLD - 0.05, 118, '1.5 s', ha='right', va='center', color=s.GREY)
    b.set(xlim=(-0.3, 2.0), xticks=[0, 0.5, 1, 1.5, 2], ylim=(-185, 185), yticks=[-150, -75, 0, 75, 150])
ax[0, 0].set_ylabel(r'angle $\varphi$ [°]')
ax[1, 0].set_ylabel(r'cart position $x$ [mm]')
fig.supxlabel('time after the catch [s]', fontsize=10)
s.save(fig, OUT)
