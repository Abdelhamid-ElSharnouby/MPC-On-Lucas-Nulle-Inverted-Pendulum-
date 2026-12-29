"""Figure res_steps.pdf: all 13 steps from -100 to +100 mm (L2, M2, M3), no selection.
Needs analysis/out/res_tests_ab.json (run res_tests_ab.py first).
Run from the repo root:  python analysis/res_fig_steps.py"""
import json, os
import numpy as np
import ch4_style as s
from lnload import load

# ---- settings ----
CTRL, T_MAX, HEIGHT = ('L2', 'M2', 'M3'), 2.5, 7.2                      # s, cm
OUT = 'res_steps.pdf'
# ------------------
runs = [r for r in json.load(open(os.path.join(s.REPO, 'analysis/out/res_tests_ab.json')))['runs'] if r['case'] == 'm100p100']
fig, ax = s.figure(HEIGHT, 1, 3, sharey=True, sharex=True)
for a, c in zip(ax, CTRL):
    R = [r for r in runs if r['ctrl'] == c]
    a.axhspan(80, 120, color=s.PALE, lw=0)
    for y in (-150, 150): a.axhline(y, color=s.RED, lw=0.9, ls=':')
    for r in R:
        d = load(os.path.join(s.REPO, 'data', r['date'], r['run'] + '.csv'), ['Time', 'Pos', '_Set_Pos'])
        i = int(np.argmax(d['_Set_Pos'] == 100)); t, x = d['Time'][i:] - d['Time'][i], d['Pos'][i:]
        jump = r.get('jump'); end = (jump['t'] if jump else r['t_drop']) if r['dropped'] else T_MAX
        m = t <= end + 1e-6
        a.plot(t[m], x[m], color=s.RED if r['dropped'] else s.BLUE, lw=1.1)
        if jump: a.plot(t[m][-1], x[m][-1], 'o', mfc='white', mec=s.RED, ms=5.5, mew=1.3, zorder=5)
        elif r['dropped']: a.plot(t[m][-1], x[m][-1], 'x', color=s.RED, ms=6, mew=1.6, zorder=5)
    k = sum(r['held'] for r in R); a.set_title(f'{c}, held {k} of {len(R)}')
    print(f"{c}: held {k} of {len(R)}; " + '; '.join(f"{r['run']} " + ('held' if r['held'] else f"drop {r['t_drop']:.2f} s, {r['cause']}") for r in R))
ax[0].set(xlim=(0, T_MAX), ylim=(-165, 185), yticks=[-150, -100, -50, 0, 50, 100, 150], xticks=[0, 1, 2])
ax[0].set_ylabel('cart position $x$ [mm]'); fig.supxlabel('time after the step [s]', fontsize=10)
s.save(fig, OUT)
