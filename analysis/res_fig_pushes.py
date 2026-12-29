"""Figure res_pushes.pdf: strength of all 74 scored pushes, held or dropped.
Needs analysis/out/res_catch_detail.json (run push_metrics.py, test_c_counts.py and res_catch_detail.py first).
The controller cuts the first peak short, so the strength is lower than the actual disturbance (Chapter 4).
Run from the repo root:  python analysis/res_fig_pushes.py"""
import json, os
import ch4_style as s

# ---- settings ----
HEIGHT, STEP, CELL, BINS = 7.0, 0.095, 3.5, (40, 70, 100)               # cm, stack step (rows), stack width and bin edges (deg/s)
OUT = 'res_pushes.pdf'
# ------------------
data = json.load(open(os.path.join(s.REPO, 'analysis/out/res_catch_detail.json')))['pushes']
fig, a = s.figure(HEIGHT); total = 0
for n, c in enumerate(('L2', 'M2', 'M3')):
    v = data[c]; total += len(v); a.axhline(-n, color=s.LIGHT, lw=0.6)
    for held, sign, style in ((True, 1, dict(marker='o', color=s.BLUE, ms=4.6, mew=0)), (False, -1, dict(marker='x', color=s.RED, ms=5, mew=1.3))):
        count = {}
        for x in sorted(abs(e['strength']) for e in v if e['held'] == held):
            k = round(x/CELL); count[k] = count.get(k, 0) + 1
            a.plot(x, -n + sign*STEP*(count[k] - 0.1), ls='', **style)
    H, D = [abs(e['strength']) for e in v if e['held']], [abs(e['strength']) for e in v if not e['held']]
    print(f'{c}: held {len(H)} of {len(v)}, strongest held {max(H):.0f}, weakest dropped {min(D):.0f} deg/s')
for x in BINS: a.axvline(x, color=s.GREY, lw=0.9, ls='--')
a.plot([], [], 'o', color=s.BLUE, ms=4.6, mew=0, label='held (above the line)'); a.plot([], [], 'x', color=s.RED, ms=5, mew=1.3, label='dropped (below the line)')
fig.legend(loc='outside upper center', ncols=2)
a.set(xlim=(0, 180), ylim=(-2.45, 0.75), yticks=[0, -1, -2], xticks=[0, 40, 70, 100, 140, 180], xlabel='push strength [°/s]'); a.set_yticklabels(['L2', 'M2', 'M3'])
a.grid(False); a.tick_params(axis='y', length=0)
print('pushes in the figure:', total); s.save(fig, OUT)
