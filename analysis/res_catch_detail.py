"""Tests C and D in detail: starting difficulty, failure modes, equal-strength pushes, track overruns.
Feeds the |xi_c| table and the text around res_drops (Section 5.4), Table 5.4 and H5.

Run first:  python analysis/test_c_counts.py   and   python analysis/push_metrics.py
Input: analysis/out/test_c_events.json (scored catches, |xi_c|), analysis/out/push_metrics.json, the CSV files.
Scored catch: recoverable by the written rule, known outcome, from 25 Nov (main set of test_c_counts.py).
EXPLORATORY: the split by |xi_c| was added on 27 Dec, after the results were known. The error of xi_c is up to
  about 0.4 rad/s (Chapter 4), so catches near an edge can belong to the neighbouring band.
Failure modes (dropped events only)
  reversal      the cart moves back by more than REVERSAL = 10 mm from the farthest point it had reached.
                'before' = dropped before the first reversal, 'after' = dropped after it. Used for all controllers,
                catches and pushes. Defined on 29 Dec, after the results were known. Thresholds from 5 to 40 mm give
                the same groups (printed).
  cause         first sample with Balance off: 'track' |x| >= 150 mm, otherwise 'angle' |phi| >= 20 deg
  position jump more than JUMP = 25 mm between two samples (the drive allows 12.5 mm at 0.5 m/s). From then on the
                position is not trusted: cause = 'not determined', and the group is taken only from the samples
                before the jump ('not determined' if the cart had not reversed by then). Rule of 29 Dec.
  not recorded  the file ends before the drop (outcome seen at the rig); group and cause are not evaluated
  above limit   share of samples with a command above 10 m/s^2 while Balance is on
Run from the repo root:  python analysis/res_catch_detail.py      Writes analysis/out/res_catch_detail.json"""
import collections, json, math, os, sys
import numpy as np
from scipy.stats import fisher_exact
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from lnload import load

XI_MAX, REVERSAL, JUMP, DT = 1.9, 10, 25, 0.025                         # rad/s, mm, mm, s
EDGES = {'thirds of 1.9 (main)': (0, XI_MAX/3, 2*XI_MAX/3, XI_MAX), 'upper cut at 1.30': (0, XI_MAX/3, 1.30, XI_MAX),
         'cuts at 0.5 and 1.0': (0, 0.5, 1.0, XI_MAX)}
GROUPS = [('campaign-1', c) for c in ('L1', 'L2', 'M2', 'M3')] + [('campaign-2', c) for c in ('N1', 'M3')]
CMD = {'L': 'aLQR', 'M': 'aMPC', 'N': 'aNN'}
CH = ['Time', 'aLQR', 'aMPC', 'aNN', 'Balance', 'Phi', 'Pos']

def wilson(k, n, z=1.96):
    p = k/n; d = 1 + z*z/n; c = (p + z*z/(2*n))/d; h = z*math.sqrt(p*(1-p)/n + z*z/(4*n*n))/d
    return max(0, c-h), min(1, c+h)

def compare(k1, n1, k2, n2):
    (l1, u1), (l2, u2) = wilson(k1, n1), wilson(k2, n2); p1, p2 = k1/n1, k2/n2; d = p1 - p2
    return dict(a=[k1, n1], b=[k2, n2], diff=d, lo=d - math.hypot(p1-l1, u2-p2), hi=d + math.hypot(u1-p1, p2-l2),
                p=float(fisher_exact([[k1, n1-k1], [k2, n2-k2]])[1]))
show = lambda q: f"{q['a'][0]}/{q['a'][1]} - {q['b'][0]}/{q['b'][1]}: {q['diff']:+.2f} [{q['lo']:+.2f}, {q['hi']:+.2f}], Fisher p {'< 0.001' if q['p'] < 0.001 else '= %.3f' % q['p']}"

def reversals(x, limit=REVERSAL):
    n, ext, s = 0, x[0], 0
    for v in x:
        if s == 0:
            if abs(v-ext) > limit: s, ext = np.sign(v-ext), v
        elif s*(v-ext) > 0: ext = v
        elif abs(v-ext) > limit: s, ext, n = -s, v, n+1
    return n

def follow(path, t0, ctrl):
    """From the first sample at t0 to the first sample with Balance off."""
    d = load(path, CH); i = int(np.argmin(np.abs(d['Time'] - t0))); on = d['Balance'] > 50; j = i
    while j < len(on) and on[j]: j += 1
    r = dict(file=path, t0=float(d['Time'][i]), duration=(j-i)*DT, recorded_to_drop=bool(j < len(on)), peak_x=float(np.abs(d['Pos'][i:max(j, i+1)]).max()))
    col = CMD[ctrl[0]]
    if col in d and j > i: r['above_limit'] = float(np.mean(np.abs(d[col][i:j])/100 > 10.05)); r['peak_cmd'] = float(np.abs(d[col][i:j]).max()/100)
    if j < len(on):
        x = d['Pos'][i:j+1]; k = np.where(np.abs(np.diff(x)) > JUMP)[0]; good = x[:k[0]+1] if len(k) else x
        group = lambda limit: 'after' if reversals(good, limit) else 'not determined' if len(k) else 'before'
        r.update(x_drop=float(x[-1]), phi_drop=float(d['Phi'][j]), group=group(REVERSAL), group_by_limit={str(q): group(q) for q in (3, 5, 10, 20, 40)},
                 jump=dict(t=float(k[0]*DT), x_before=float(x[k[0]]), x_after=float(x[k[0]+1])) if len(k) else None,
                 cause='not determined' if len(k) else 'track' if abs(x[-1]) >= 150 else 'angle' if abs(d['Phi'][j]) >= 20 else 'other')
    return r

for f in ('test_c_events.json', 'push_metrics.json'):
    if not os.path.exists('analysis/out/'+f): sys.exit(f'analysis/out/{f} is missing: run test_c_counts.py and push_metrics.py first')
events = json.load(open('analysis/out/test_c_events.json'))
catches = collections.OrderedDict((g, []) for g in GROUPS)
for e in events:
    if e['rec'] is not True or e['date'] == '2026-11-24' or e['out'][:4] not in ('held', 'drop'): continue   # rec can be the text 'False'
    p = f"data/{e['date']}/{e['ctrl']}_{'C_catch' if e['test'] == 'C' else 'D_push'}_r{e['run']}.csv"
    catches[(e['tag'], e['ctrl'])].append(dict(id=f"{e['test']} r{e['run']} {e['ev']}", date=e['date'], xi=abs(e['xi']), held=e['out'][:4] == 'held', **follow(p, e['t'], e['ctrl'])))
out = dict(settings=dict(xi_max=XI_MAX, reversal_mm=REVERSAL, jump_mm=JUMP, edges=EDGES), catches={f'{t} {c}': v for (t, c), v in catches.items()})

print('=== Scored catches by |xi_c| without bins [rad/s] (exploratory) ===')
out['no_bins'] = {}
for (t, c), v in catches.items():
    H, D = sorted(e['xi'] for e in v if e['held']), sorted(e['xi'] for e in v if not e['held']); X = [e['xi'] for e in v]
    q = out['no_bins'][f'{t} {c}'] = dict(n=len(v), held=len(H), median=float(np.median(X)), q1=float(np.percentile(X, 25)), q3=float(np.percentile(X, 75)),
        largest_held=H[-1], smallest_dropped=D[0], held_above_smallest_dropped=sum(h >= D[0]-1e-9 for h in H), dropped=[round(v, 3) for v in D])
    print(f"{t} {c}: {len(H)}/{len(v)} held | median {q['median']:.2f} [{q['q1']:.2f}-{q['q3']:.2f}] | largest held {H[-1]:.3f}, smallest dropped {D[0]:.3f}"
          + ('  -> separated' if H[-1] < D[0] else f"  -> overlap ({q['held_above_smallest_dropped']} held at or above the smallest dropped)") + f"\n      dropped at {', '.join(f'{x:.2f}' for x in D)}")

def bands(v, edges): return [(sum(e['held'] for e in v if lo <= e['xi'] < hi), sum(lo <= e['xi'] < hi for e in v)) for lo, hi in zip(edges, edges[1:])]
print('\n=== Held / scored per band of |xi_c| (exploratory) ==='); out['bands'] = {}
for name, edges in EDGES.items():
    print(f"-- {name}: " + ' | '.join(f'{lo:.2f}-{hi:.2f}' for lo, hi in zip(edges, edges[1:]))); B = {}
    for (t, c), v in catches.items():
        B[f'{t} {c}'] = bands(v, edges); print(f"   {t} {c}: " + '  '.join(f'{k}/{n}' for k, n in B[f'{t} {c}']))
    D = []
    for (k1, n1), (k2, n2), lo, hi in zip(B['campaign-1 M3'], B['campaign-1 L2'], edges, edges[1:]):
        D.append(compare(k1, n1, k2, n2) if n1 and n2 else None); print(f'   M3 - L2, {lo:.2f}-{hi:.2f}: ' + (show(D[-1]) if D[-1] else '-'))
    out['bands'][name] = dict(edges=edges, counts=B, m3_minus_l2=D)
print('-- M3 and L2 (campaign-1) before and after the choice of M3, thirds of 1.9'); out['bands_by_choice'] = {}
for lab, ok in (('25 Nov - 2 Dec', lambda d: d <= '2026-12-02'), ('7 Dec', lambda d: d > '2026-12-02')):
    for c in ('M3', 'L2'):
        b = out['bands_by_choice'][f'{lab} {c}'] = bands([e for e in catches[('campaign-1', c)] if ok(e['date'])], EDGES['thirds of 1.9 (main)'])
        print(f'   {lab} {c}: ' + '  '.join(f'{k}/{n}' for k, n in b))

pushes = collections.OrderedDict((c, []) for c in ('L2', 'M2', 'M3'))
for e in json.load(open('analysis/out/push_metrics.json')):
    if e['excluded'] or e['outcome'] not in ('held', 'dropped') or e['ctrl'] not in pushes: continue
    pushes[e['ctrl']].append(dict(id=f"D r{e['run']} {e['lab']}".strip(), date=e['date'], strength=e['S'], held=e['outcome'] == 'held', **follow(f"data/{e['date']}/{e['ctrl']}_D_push_r{e['run']}.csv", e['t_tap'], e['ctrl'])))
out['pushes'] = pushes

print('\n=== Failure modes of the drops ==='); out['failure_modes'] = {}
for test, data in (('catches', {f'{t} {c}': v for (t, c), v in catches.items()}), ('pushes', pushes)):
    for name, v in data.items():
        D = [e for e in v if not e['held']]; R = [e for e in D if e['recorded_to_drop']]; H = [e for e in v if e['held']]
        first, ret = [e for e in R if e['group'] == 'before'], [e for e in R if e['group'] == 'after']; U = 'not determined'
        med = lambda E, k: float(np.median([e[k] for e in E if k in e])) if any(k in e for e in E) else None
        q = out['failure_modes'][f'{test} {name}'] = dict(drops=len(D), before=len(first), after=len(ret), group_not_determined=sum(e['group'] == U for e in R), not_recorded=len(D)-len(R),
            before_s=[min(e['duration'] for e in first), max(e['duration'] for e in first)] if first else None,
            after_s=[min(e['duration'] for e in ret), max(e['duration'] for e in ret)] if ret else None,
            track=sum(e['cause'] == 'track' for e in R), angle=sum(e['cause'] == 'angle' for e in R), cause_not_determined=sum(e['cause'] == U for e in R),
            peak_130=sum(e['peak_x'] >= 130 for e in D), above_limit_drops=med(D, 'above_limit'), above_limit_held=med(H, 'above_limit'), peak_x_held=med(H, 'peak_x'))
        rng = lambda r: f' ({r[0]:.2f}-{r[1]:.2f} s)' if r else ''; pc = lambda x: '-' if x is None else f'{100*x:.0f} %'
        print(f"{test} {name}: {len(D)} drops | before the first reversal {len(first)}{rng(q['before_s'])}, after it {len(ret)}{rng(q['after_s'])}, not determined {q['group_not_determined']}, not recorded {q['not_recorded']} | track {q['track']}, angle {q['angle']}, not determined {q['cause_not_determined']}"
              f" | peak >= 130 mm {q['peak_130']} | above 10 m/s2: drops {pc(q['above_limit_drops'])}, held {pc(q['above_limit_held'])} | median peak, held {q['peak_x_held']:.0f} mm")

every = [(n, e) for n, v in list(out['catches'].items()) + [('pushes '+c, v) for c, v in pushes.items()] for e in v if not e['held'] and e['recorded_to_drop']]
print('-- Drops with a position jump:')
for n, e in every:
    if e['jump']: print(f"   {n} {e['id']}: {e['jump']['x_before']:.0f} -> {e['jump']['x_after']:.0f} mm after {e['jump']['t']:.2f} s, group {e['group']}, cause not determined")
print('-- Dropped before the first reversal, by reversal threshold [mm]:')
for q in ('3', '5', '10', '20', '40'): print(f"   {q:>2s}: " + ', '.join(f"{n} {sum(e['group_by_limit'][q] == 'before' for m, e in every if m == n)}" for n in dict.fromkeys(n for n, _ in every)))

print('\n=== Pushes per strength bin [deg/s], held / scored ==='); out['push_bins'] = {}
S = lambda c, lo, hi: (sum(e['held'] for e in pushes[c] if lo <= abs(e['strength']) < hi), sum(lo <= abs(e['strength']) < hi for e in pushes[c]))
for lo, hi in ((0, 40), (40, 70), (70, 100), (100, 1e9)):
    b = {c: S(c, lo, hi) for c in pushes}; lab = f'{lo}-{hi}' if hi < 1e9 else f'{lo} and above'
    q = compare(*b['L2'], *b['M3']) if b['L2'][1] and b['M3'][1] else None; out['push_bins'][lab] = dict(counts=b, l2_minus_m3=q)
    print(f"   {lab:13s} " + '  '.join(f'{c} {k}/{n}' for c, (k, n) in b.items()) + f'   L2 - M3: {show(q)}')
for c, v in pushes.items(): print(f"   {c}: strongest held {max(abs(e['strength']) for e in v if e['held']):.0f}, weakest dropped {min(abs(e['strength']) for e in v if not e['held']):.0f} deg/s, negative side {sum(e['strength'] < 0 for e in v)} of {len(v)}")

print('\n=== N1 against M3 (campaign-2): drops at the track limit ===')
tr = {c: sum(1 for e in catches[('campaign-2', c)] if e.get('cause') == 'track' and not e['held']) for c in ('N1', 'M3')}
q = out['overruns_n1_m3'] = compare(tr['N1'], len(catches[('campaign-2', 'N1')]), tr['M3'], len(catches[('campaign-2', 'M3')])); print('   N1 - M3:', show(q))
T = [e for e in events if e['src'] == 'C24trig']; out['trigger_24nov'] = dict(collections.Counter(f"{e['ctrl']} {e['out']}" for e in T))
print('\n24 Nov files with Balance as trigger (separate, no reliable xi_c):', out['trigger_24nov'])
json.dump(out, open('analysis/out/res_catch_detail.json', 'w'), indent=1); print('\nSaved analysis/out/res_catch_detail.json')
