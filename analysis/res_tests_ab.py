"""Tests A and B: hold quality, time to the band, large step and command agreement. Feeds Table 5.1.

Runs used
  Test A       logged 'valid' or 'step_up_only' (the step 0 -> 30 mm lies at the start of the file).
               The L1 files recorded without a trigger (r1-r4) contain no usable step and are listed as not used.
  Test B       all runs. 0 -> 100 mm: the comparison of L2 and M2 uses 28 Nov (same day, homed before every
               recording); the runs of 24 and 25 Nov are printed as supplementary groups.
Definitions (t = 0 is the first sample with the set-point at its new value)
  hold window  from t = START to the step back, the drop or the end of the file. START = 2.0 s (main value) and
               1.5 s (second value). Windows shorter than MIN_WINDOW are not evaluated. START and MIN_WINDOW were
               chosen after the data had been seen. MIN_WINDOW is shorter than one oscillation period of the
               position (roughly 0.9 to 1.7 s, see 'period').
  mean, std, peak-to-peak   of the cart position in the hold window (std with n - 1).
  time to the band   'stays': first time from which |x - set-point| <= 20 mm holds until the end of the phase
               (main value); 'enters': first sample inside the band. This definition replaced 'enters' after the
               results were known.
  held         Balance on for at least 1.5 s after the step. Drop cause: |x| >= 150 mm or |phi| >= 20 deg in the
               first sample with Balance off. If the position jumps by more than JUMP = 25 mm between two samples
               before the drop (the drive allows 12.5 mm), the cause is 'not determined'. The run still counts as failed.
  period       oscillation period in the hold window: first local maximum of the autocorrelation after its first zero.
               Only for windows of at least 2 s. A rough estimate, because these windows contain few periods.
  command agreement   MPC command against LQR command of the same sample (Balance on, qpIter <= 1), slope of a
               straight-line fit. The calculated gain ratios come from check_mpc_command.py.
Run from the repo root:  python analysis/res_tests_ab.py      Writes analysis/out/res_tests_ab.json"""
import collections, csv, json, math, os, sys
import numpy as np
from scipy.stats import fisher_exact
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from lnload import load

STARTS, MIN_WINDOW, BAND, HOLD, JUMP, DT = (2.0, 1.5), 0.75, 20, 1.5, 25, 0.025        # s, s, mm, s, mm, s
TARGET = {'p30': 30, '0p100': 100, 'm100p100': 100}
CMD = {'L': 'aLQR', 'M': 'aMPC'}
EPS = 1e-6

def wilson(k, n, z=1.96):
    p = k/n; d = 1 + z*z/n; c = (p + z*z/(2*n))/d; h = z*math.sqrt(p*(1-p)/n + z*z/(4*n*n))/d
    return max(0, c-h), min(1, c+h)

def compare(k1, n1, k2, n2):
    (l1, u1), (l2, u2) = wilson(k1, n1), wilson(k2, n2); p1, p2 = k1/n1, k2/n2; d = p1 - p2
    return dict(diff=d, lo=d - math.hypot(p1-l1, u2-p2), hi=d + math.hypot(u1-p1, p2-l2),
                p=float(fisher_exact([[k1, n1-k1], [k2, n2-k2]])[1]))

def period(x):
    n = len(x)
    if n*DT < 2.0: return None
    x = x - x.mean(); r = np.correlate(x, x, 'full')[n-1:]/np.arange(n, 0, -1); neg = np.where(r < 0)[0]
    if not len(neg): return None
    for k in range(neg[0]+1, int(0.8*n)):
        if r[k] > 0 and r[k] == r[max(0, k-5):k+6].max(): return float(k*DT)
    return None

runs, unused = [], []
for r in csv.DictReader(open('log.csv', encoding='utf-8-sig')):
    if r['test'] not in ('A', 'B'): continue
    name = f"{r['buildID']}_{r['test']}_{r['case']}_r{r['run']}"
    if r['test'] == 'A' and r['result'] not in ('valid', 'step_up_only'):
        unused.append(dict(run=name, result=r['result'], note=r['notes'][:110])); continue
    d = load(f"data/{r['date']}/{name}.csv", ['Time', 'aLQR', 'aMPC', 'Balance', 'Phi', 'Pos', '_Set_Pos', 'qpIter'])
    t, x, on, goal = d['Time'], d['Pos'], d['Balance'] > 50, TARGET[r['case']]
    i = int(np.argmax(d['_Set_Pos'] == goal))
    if d['_Set_Pos'][i] != goal or t[i] > 0.2: sys.exit(f'{name}: no step at the start of the file')
    j = i
    while j < len(t) and on[j] and d['_Set_Pos'][j] == goal: j += 1           # end of the phase
    dropped = j < len(t) and not on[j]
    ts, xs = t[i:j] - t[i], x[i:j]; inside = np.abs(xs - goal) <= BAND
    k = len(inside)
    while k > 0 and inside[k-1]: k -= 1
    e = dict(run=name, date=r['date'], time=r['time'], ctrl=r['buildID'], case=r['case'], result_log=r['result'],
             x_start=float(xs[0]), phase=len(xs)*DT, dropped=bool(dropped), held=bool(not dropped and len(xs)*DT >= HOLD),
             peak_x=float(np.abs(xs).max()), peak_cmd=float(np.abs(d[CMD[r['buildID'][0]]][i:j]).max()/100),
             enters=float(ts[np.argmax(inside)]) if inside.any() else None,
             stays=float(ts[k]) if k < len(inside) and not dropped else None)
    if dropped:
        q = x[i:j+1]; k = np.where(np.abs(np.diff(q)) > JUMP)[0]
        e.update(t_drop=float(t[j]-t[i]), x_drop=float(x[j]), phi_drop=float(d['Phi'][j]),
                 jump=dict(t=float(t[i+k[0]]-t[i]), x_before=float(q[k[0]]), x_after=float(q[k[0]+1])) if len(k) else None,
                 cause='not determined' if len(k) else 'track' if abs(x[j]) >= 150 else 'angle' if abs(d['Phi'][j]) >= 20 else 'other')
    for s in STARTS:
        h = xs[ts >= s - EPS]; w = len(h)*DT
        ok = not dropped and w >= MIN_WINDOW - EPS
        e[f'hold{s}'] = dict(window=w, used=ok, **(dict(mean=float(h.mean()), std=float(h.std(ddof=1)),
                             p2p=float(np.ptp(h)), period=period(h)) if ok else {}))
    runs.append(e)

ptext = lambda p: '< 0.001' if p < 0.001 else f'= {p:.3f}'
f = lambda v, n=2: '-' if v is None else f'{v:.{n}f}'
print('NOT USED (no usable step in the file):'); [print(f"   {u['run']:14s} {u['result']:9s} {u['note']}") for u in unused]

groups = collections.OrderedDict()
for e in runs: groups.setdefault((e['case'], e['ctrl'], e['date']), []).append(e)
summary = []
for case in ('p30', '0p100', 'm100p100'):
    print(f'\n=== {case} ===')
    for (c, ctrl, day), E in groups.items():
        if c != case: continue
        k, n = sum(e['held'] for e in E), len(E); lo, hi = wilson(k, n)
        g = dict(case=c, ctrl=ctrl, date=day, n=n, held=k, wilson=[lo, hi])
        print(f'\n{ctrl} {day}: held {k}/{n} [{lo:.2f}, {hi:.2f}]')
        print('   run     time   start  enters stays |  window mean  std  p2p period (from 2.0 s) |  window mean  std  p2p (from 1.5 s) | peak x, peak command')
        for e in E:
            a, b = e['hold2.0'], e['hold1.5']
            row = lambda h, per: (f"{h['window']:6.2f} {h['mean']:6.1f} {h['std']:4.1f} {h['p2p']:4.0f}" + (f" {f(h['period']):>6s}" if per else '')) if h['used'] else f"{h['window']:6.2f}  not evaluated"
            end = f"  DROP {e['t_drop']:.2f} s, {e['cause']} (x {e['x_drop']:.0f} mm, phi {e['phi_drop']:.0f} deg)" if e['dropped'] else ''
            if e.get('jump'): end += f", position jump {e['jump']['x_before']:.0f} -> {e['jump']['x_after']:.0f} mm at {e['jump']['t']:.2f} s"
            print(f"   r{e['run'].split('_r')[1]:<5s} {e['time']} {e['x_start']:6.0f} {f(e['enters']):>7s} {f(e['stays']):>5s} | {row(a, True):36s} | {row(b, False):24s} | {e['peak_x']:.0f} mm, {e['peak_cmd']:.1f} m/s2{end}")
        for s in STARTS:
            H = [e[f'hold{s}'] for e in E if e[f'hold{s}']['used']]
            if not H: continue
            sd = [h['std'] for h in H]
            q = dict(n=len(H), mean=float(np.mean([h['mean'] for h in H])), std=float(np.mean(sd)), std_min=min(sd), std_max=max(sd),
                     p2p=float(np.mean([h['p2p'] for h in H])), window_min=min(h['window'] for h in H), window_max=max(h['window'] for h in H),
                     periods=[h['period'] for h in H if h['period']])
            g[f'hold{s}'] = q
            print(f"   from {s} s: n {q['n']}, mean {q['mean']:.1f}, std {q['std']:.1f} ({q['std_min']:.1f}-{q['std_max']:.1f}), p2p {q['p2p']:.0f} mm, windows {q['window_min']:.2f}-{q['window_max']:.2f} s"
                  + (f", period median {np.median(q['periods']):.2f} s (n {len(q['periods'])})" if q['periods'] else ''))
        if case != 'p30':
            for key in ('stays', 'enters'):
                v = [e[key] for e in E if e[key] is not None]; g[key] = v
                if v: print(f"   {key:6s}: {min(v):.2f}-{max(v):.2f} s, median {np.median(v):.2f} s (n {len(v)} of {n})")
        summary.append(g)

print('\n=== Test A: L1 before and after M1 (24 Nov, drift check) ===')
A = [e for e in runs if e['ctrl'] == 'L1' and e['case'] == 'p30']; m1 = min(e['time'] for e in runs if e['ctrl'] == 'M1')
drift = {}
for lab, E in (('before M1', [e for e in A if e['time'] < m1]), ('after M1', [e for e in A if e['time'] > m1])):
    drift[lab] = {str(s): [round(e[f'hold{s}']['std'], 2) for e in E if e[f'hold{s}']['used']] for s in STARTS}
    print(f'   L1 {lab}:', ' | '.join(f'std from {s} s ' + ', '.join(f'{v:.1f}' for v in drift[lab][s]) for s in drift[lab]))

print('\n=== Large step, differences (Newcombe 95 %, Fisher) ===')
big = {e: [r['held'] for r in runs if r['ctrl'] == e and r['case'] == 'm100p100'] for e in ('L2', 'M2', 'M3')}
diffs = {}
for a, b in (('M3', 'L2'), ('M3', 'M2')):
    q = diffs[f'{a}-{b}'] = compare(sum(big[a]), len(big[a]), sum(big[b]), len(big[b]))
    print(f"   {a} {sum(big[a])}/{len(big[a])} - {b} {sum(big[b])}/{len(big[b])}: {q['diff']:+.2f} [{q['lo']:+.2f}, {q['hi']:+.2f}], Fisher p {ptext(q['p'])}")

print('\n=== Command agreement at the same sample ===')
agree = {}
for lab, sel in (('M1 build, test A: aMPC (M1) against aLQR (L1)', lambda e: e['ctrl'] == 'M1'),
                 ('L2 build, 0 -> 100 mm, 28 Nov: aMPC (M2 weights and limits) against aLQR (L2)', lambda e: e['ctrl'] == 'L2' and e['date'] == '2026-11-28')):
    a, b = [], []
    for e in filter(sel, runs):
        d = load(f"data/{e['date']}/{e['run']}.csv"); m = (d['Balance'] > 50) & (d['qpIter'] <= 1)
        a.append(d['aLQR'][m]/100); b.append(d['aMPC'][m]/100)
    a, b = np.concatenate(a), np.concatenate(b)
    q = agree[lab] = dict(n=len(a), slope=float(np.polyfit(a, b, 1)[0]), corr=float(np.corrcoef(a, b)[0, 1]), rms=float(np.sqrt(np.mean((b-a)**2))))
    print(f"   {lab}: n {q['n']}, slope {q['slope']:.3f}, corr {q['corr']:.3f}, RMS difference {q['rms']:.2f} m/s2")

os.makedirs('analysis/out', exist_ok=True)
json.dump(dict(settings=dict(starts=STARTS, min_window=MIN_WINDOW, band=BAND), unused=unused, runs=runs, summary=summary,
               drift=drift, large_step=diffs, agreement=agree), open('analysis/out/res_tests_ab.json', 'w'), indent=1)
print('\nSaved analysis/out/res_tests_ab.json')
