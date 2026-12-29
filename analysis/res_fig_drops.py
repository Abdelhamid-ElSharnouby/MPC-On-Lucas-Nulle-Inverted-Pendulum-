"""Figure res_drops.pdf: cart position in every dropped catch and push of L2 and M3 (campaign-1), no selection.
Needs analysis/out/res_catch_detail.json (run test_c_counts.py, push_metrics.py and res_catch_detail.py first).
Curves whose first movement goes to negative x are mirrored, so that all start upwards.
Red: dropped before the first reversal of the cart. Blue: after it. A reversal is a movement back by more than 10 mm.
Grey, open circle: the recorded position jumps, group not determined; the curve ends at the jump.
Run from the repo root:  python analysis/res_fig_drops.py"""
import json, os
import numpy as np
import ch4_style as s
from lnload import load

# ---- settings ----
HEIGHT, T_MAX, DT = 11.0, 1.3, 0.025                                    # cm, s, s
OUT = 'res_drops.pdf'
# ------------------
data = json.load(open(os.path.join(s.REPO, 'analysis/out/res_catch_detail.json')))
PANELS = [[('L2, catches', data['catches']['campaign-1 L2']), ('M3, catches', data['catches']['campaign-1 M3'])],
          [('L2, pushes', data['pushes']['L2']), ('M3, pushes', data['pushes']['M3'])]]
COLOUR = {'before': s.RED, 'after': s.BLUE, 'not determined': s.GREY}
fig, ax = s.figure(HEIGHT, 2, 2, sharex=True, sharey=True)
for r in (0, 1):
    for c in (0, 1):
        a, (title, v) = ax[r, c], PANELS[r][c]; D = [e for e in v if not e['held']]
        for y in (-150, 150): a.axhline(y, color='black', lw=0.9, ls=':')
        for e in sorted(D, key=lambda e: e['group'] == 'before'):
            d = load(os.path.join(s.REPO, e['file']), ['Time', 'Pos']); i = int(np.argmin(np.abs(d['Time'] - e['t0'])))
            n = round((e['jump']['t'] if e['jump'] else e['duration'])/DT); x = d['Pos'][i:i+n+1]; t = np.arange(len(x))*DT
            far = np.where(np.abs(x - x[0]) > 10)[0]; x = x*(np.sign(x[far[0]] - x[0]) if len(far) else 1)
            col = COLOUR[e['group']]; a.plot(t, x, color=col, lw=1.0)
            if e['jump']: a.plot(t[-1], x[-1], 'o', mfc='white', mec=col, ms=5, mew=1.2, zorder=5)
            else: a.plot(t[-1], x[-1], 'x', color=col, ms=5, mew=1.3, zorder=5)
        k = {g: sum(e['group'] == g for e in D) for g in COLOUR}
        a.set_title(f'{title}: {len(D)} dropped'); print(title, len(D), k, '| position jump:', [e['id'] for e in D if e['jump']])
ax[0, 0].set(xlim=(0, T_MAX), ylim=(-185, 185), yticks=[-150, -75, 0, 75, 150], xticks=[0, 0.5, 1])
for lab, g in (('before the first reversal', 'before'), ('after the first reversal', 'after'), ('not determined', 'not determined')): ax[0, 0].plot([], [], color=COLOUR[g], label=lab)
h, l = ax[0, 0].get_legend_handles_labels(); fig.legend(h, l, loc='outside upper center', ncols=3)
fig.supylabel('cart position $x$ [mm]', fontsize=10); fig.supxlabel('time after the catch or the onset of the push [s]', fontsize=10)
s.save(fig, OUT)
