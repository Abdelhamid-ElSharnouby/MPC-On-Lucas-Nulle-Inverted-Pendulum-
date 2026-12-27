"""Figure for the scoring rules of Chapter 5: how a push is measured and scored.
Two M3 pushes of similar strength, one held and one dropped.
Put this file into <MPC repo>/analysis/ (next to ch4_style.py and lnload.py) and run it there."""
import os

import numpy as np

import ch4_style as s
from lnload import load

# ---- settings (scoring rules, see push_metrics.py) ----
RUNS = [('data/2026-12-02/M3_D_push_r36.csv', -77, 'held'),     # file, strength noted in log.csv [deg/s], title
        ('data/2026-12-07/M3_D_push_r47.csv', -72, 'dropped')]
QUIET, X_START, X_DROP = 15, 20, 150        # deg/s, mm, mm
OUT = 'ch5_push_scoring.pdf'
# -------------------------------------------------------

fig, ax = s.figure(10.5, 2, 2, sharex=True, sharey='row')
for c, (path, logged, title) in enumerate(RUNS):
    d = load(os.path.join(s.REPO, path), ['Time', 'Balance', 'phi_dot', 'Pos'])
    time, w, x, on = d['Time'], d['phi_dot'], d['Pos'], d['Balance'] > 50
    sg = np.sign(logged)
    e = next(k for k in range(1, len(w)-1) if on[k] and sg*w[k] >= sg*w[k-1] and sg*w[k] >= sg*w[k+1]
             and abs(w[k] - logged) <= max(3, 0.1*abs(logged)))              # first extremum
    o = e
    while o > 0 and abs(w[o-1]) >= QUIET:
        o -= 1
    o -= 1                                                                   # onset: last quiet sample
    j = o
    while j < len(on) and on[j] and time[j] - time[o] <= 2.0:
        j += 1
    r = e + int(np.argmax(-sg*w[e:j]))                                       # response peak: largest opposite value
    dropped = j < len(on) and not on[j]
    t = time - time[o]
    print(f'{path}: onset {time[o]:.3f} s, strength {w[e]:.0f} deg/s, response peak {w[r]:.0f} deg/s, '
          f'start {x[o]:.0f} mm, peak |x| {np.abs(x[o:j]).max():.0f} mm, dropped {dropped}'
          + (f' after {t[j]:.3f} s' if dropped else ''))

    show = (t >= -0.3 - 1e-6) & (t <= 1.0)
    act, k = show & on & (np.arange(len(t)) <= j), ax[0, c]
    k.axvspan(-0.3, 0, color=s.PALE, lw=0)
    k.plot(t[act], w[act], color=s.BLUE, marker='o', ms=2.5, lw=1.2)
    k.plot(t[e], w[e], 'o', color=s.RED, ms=6)
    k.plot(t[r], w[r], 's', mfc='white', mec=s.BLUE, ms=6, mew=1.4)
    k.annotate('strength', xy=(t[e], w[e]), xytext=(0.2, -118), color=s.RED, va='center',
               arrowprops=dict(arrowstyle='-', color=s.RED, lw=0.7, shrinkB=4))
    k.annotate('response peak', xy=(t[r], w[r]), xytext=(t[r] + 0.09, 137), color=s.BLUE, va='center',
               arrowprops=dict(arrowstyle='-', color=s.BLUE, lw=0.7, shrinkB=4))
    k.text(-0.15, 137, 'quiet', ha='center', va='center')
    k.set(title=f'M3, {title}', ylim=(-155, 160), yticks=[-150, -75, 0, 75, 150], xlim=(-0.3, 1.0))

    b = ax[1, c]
    b.axvspan(-0.3, 0, color=s.PALE, lw=0)
    b.plot(t[show], x[show], color=s.GREY, lw=1.0)
    b.plot(t[act], x[act], color=s.BLUE, lw=1.8)
    for y in (-X_START, X_START):
        b.plot([-0.3, 0], [y, y], color=s.GREY, lw=0.9, ls='--')
    b.axhline(X_DROP, color=s.RED, lw=0.9, ls=':')
    if dropped:
        b.plot([t[j-1], t[j]], x[[j-1, j]], color=s.BLUE, lw=1.8)
        b.plot(t[j], x[j], 'x', color=s.RED, ms=7, mew=1.8)
        b.text(t[j] - 0.05, 168, 'drop', color=s.RED, ha='right', va='center')
    b.set(ylim=(-35, 185), yticks=[0, 50, 100, 150], xticks=[-0.25, 0, 0.25, 0.5, 0.75, 1])
ax[0, 0].set_ylabel(r'$\hat{\dot\varphi}$ [°/s]')
ax[1, 0].set_ylabel(r'cart position $x$ [mm]')
fig.supxlabel('time after the onset of the push [s]', fontsize=10)
s.save(fig, OUT)
