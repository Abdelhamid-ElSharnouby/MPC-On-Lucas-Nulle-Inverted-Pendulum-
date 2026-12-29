"""Figure res_catch_xi.pdf: all 164 scored catches by starting difficulty |xi_c|, held or dropped (exploratory).
Needs analysis/out/res_catch_detail.json (run test_c_counts.py and res_catch_detail.py first).
Many catches have the same |xi_c| because the angle is recorded in steps of 1 deg. Equal values are stacked.
Run from the repo root:  python analysis/res_fig_catch_xi.py"""
import json, os
import ch4_style as s

# ---- settings ----
ROWS = [('campaign-1', 'L1'), ('campaign-1', 'L2'), ('campaign-1', 'M2'), ('campaign-1', 'M3'), ('campaign-2', 'N1'), ('campaign-2', 'M3')]
HEIGHT, STEP, CELL, GAP = 11.5, 0.085, 0.035, 0.7                       # cm, stack step (rows), stack width (rad/s), space between campaigns
CUTS, ERROR = (1.9/3, 2*1.9/3), 0.4                                     # rad/s
OUT = 'res_catch_xi.pdf'
# ------------------
data = json.load(open(os.path.join(s.REPO, 'analysis/out/res_catch_detail.json')))['catches']
fig, a = s.figure(HEIGHT); ticks, labels, total = [], [], 0
for n, (tag, c) in enumerate(ROWS):
    y = -n - (GAP if tag == 'campaign-2' else 0); v = data[f'{tag} {c}']; ticks.append(y); labels.append(c); total += len(v)
    a.axhline(y, color=s.LIGHT, lw=0.6)
    for held, sign, style in ((True, 1, dict(marker='o', color=s.BLUE, ms=4.2, mew=0)), (False, -1, dict(marker='x', color=s.RED, ms=4.6, mew=1.3))):
        count = {}
        for x in sorted(e['xi'] for e in v if e['held'] == held):
            k = round(x/CELL); count[k] = count.get(k, 0) + 1
            a.plot(x, y + sign*STEP*(count[k] - 0.2), ls='', **style)
    k = sum(e['held'] for e in v); a.text(1.94, y, f'{k} of {len(v)}', va='center')
    X, D = [e['xi'] for e in v if e['held']], [e['xi'] for e in v if not e['held']]
    print(f'{tag} {c}: held {k} of {len(v)}, largest held {max(X):.2f}, smallest dropped {min(D):.2f} rad/s')
for x in CUTS: a.axvline(x, color=s.GREY, lw=0.9, ls='--')
top = 0.95
a.text(1.94, top, 'held', va='center')
a.text(0.01, top, 'campaign-1', va='center', color=s.GREY); a.text(0.01, -4 - GAP + top, 'campaign-2', va='center', color=s.GREY)
low = ticks[-1] - 0.62
a.errorbar(0.95, low, xerr=ERROR, color=s.GREY, capsize=3, lw=1, marker='.', ms=4); a.text(1.40, low, r'error of one value, up to $\pm0.4$', va='center', color=s.GREY)
a.plot([], [], 'o', color=s.BLUE, ms=4.2, mew=0, label='held (above the line)'); a.plot([], [], 'x', color=s.RED, ms=4.6, mew=1.3, label='dropped (below the line)')
fig.legend(loc='outside upper center', ncols=2)
a.set(xlim=(-0.03, 1.9), ylim=(low - 0.3, top + 0.25), yticks=ticks, xticks=[0, 0.5, 1, 1.5, 1.9], xlabel=r'starting difficulty $|\xi_c|$ [rad/s]'); a.set_yticklabels(labels)
a.grid(False); a.tick_params(axis='y', length=0)
print('catches in the figure:', total); s.save(fig, OUT)
