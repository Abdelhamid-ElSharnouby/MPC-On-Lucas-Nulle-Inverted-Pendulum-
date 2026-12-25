"""Test D (pushes): per-push margin and saturation, matched to log.csv.
Strength = first phi_dot extremum after tap onset, signed (as logged at the rig). The script finds that
extremum in the CSV (same sign, within 10 % / 3 deg/s of the logged value, t >= 0.3 s, Balance on),
takes the tap onset as the last sample before it with |phi_dot| < 15 deg/s, and measures from the onset
to the drop (Balance off) or onset + 2.0 s, whichever comes first.
Main set: pushes with a logged strength and no EXCLUDED note (300 ms window, start |Pos| <= 20 mm).
rule_drop_recovered pushes (software drop rule fired, pendulum physically re-caught) are scored as dropped
by the predefined fail criterion (decision 25 Dec, Lab_Plan_Dec2026 section 10); flagged rdr in the output.
Run from the repo root:  python analysis/push_metrics.py"""
import csv, re, sys, os, json, numpy as np
sys.path.insert(0, 'analysis'); from lnload import load
CH = ['Time','aLQR','aMPC','aNN','x_dot','phi_dot','Balance','Phi','Pos','qpIter']
CMD = {'L1':'aLQR','L2':'aLQR','M1':'aMPC','M2':'aMPC','M3':'aMPC','N1':'aNN'}
WIN = 2.0
rows = [r for r in csv.DictReader(open(sys.argv[1] if len(sys.argv) > 1 else 'log.csv')) if r['test'] == 'D']
out, problems = [], []
for r in rows:
    n = r['notes']; res = r['result'].split('+')
    segs = re.findall(r'\b([AB]): (.*?)(?=\b[AB]: |$)', n) if '+' in r['result'] and 'A: tap' in n else [('', n)]
    for k, (lab, seg) in enumerate(segs):
        m = re.search(r'strength ~?([+-]?\d+)', seg)
        if not m: continue
        S = float(m.group(1)); sp = re.search(r'start Pos (-?\d+)', seg)
        excl = 'EXCLUDED' in seg
        why = ('300 ms window' if ('window' in seg or 'tap at 0.' in seg) else 'start Pos > 20') if excl else ''
        outc = res[k] if k < len(res) else res[0]
        rdr = r['result'] == 'rule_drop_recovered'
        if rdr: outc = 'dropped'   # predefined drop rule (|x| >= 150 mm) fired; pendulum physically re-caught
        tap_hint = re.search(r'tap ~?(\d+\.\d+) s', seg)
        f = f"data/{r['date']}/{r['buildID']}_D_push_r{r['run']}.csv"
        e = dict(date=r['date'], ctrl=r['buildID'], tag=r['tag'], run=int(r['run']), lab=lab, S=S,
                 start_pos=float(sp.group(1)) if sp else None, outcome=outc, excluded=excl, why=why, rdr=rdr)
        if not os.path.exists(f): problems.append((f, 'missing')); continue
        d = load(f, CH); t, w, b = d['Time'], d['phi_dot'], d['Balance'] > 50
        tol = max(3.0, 0.1 * abs(S)); cand = None
        for i in range(1, len(t) - 1):
            if t[i] < (tap_hint and float(tap_hint.group(1)) - 0.1 or 0.0) or not b[i]: continue
            ext = (w[i] <= w[i-1] and w[i] <= w[i+1]) if S < 0 else (w[i] >= w[i-1] and w[i] >= w[i+1])
            if ext and abs(w[i] - S) <= tol: cand = i; break
        if cand is None: problems.append((f, lab, f'no phi_dot extremum near {S:+.0f}')); continue
        i0 = cand
        while i0 > 0 and abs(w[i0-1]) >= 15: i0 -= 1
        i0 = max(i0 - 1, 0)
        j = i0
        while j < len(t) and b[j] and t[j] - t[i0] <= WIN: j += 1
        pos = np.abs(d['Pos'][i0:j]); col = CMD[r['buildID']]
        e.update(t_tap=float(t[i0]), t_ext=float(t[cand]), dropped_in_window=bool(j < len(t) and not b[j]),
                 peak_x=float(pos.max()), margin=150 - float(pos.max()))
        if col in d:
            a = np.abs(d[col][i0:j]) / 100.0
            e.update(over10=float(np.mean(a > 10.05)), sat=float(np.mean(a >= 9.9)), peak_a=float(a.max()),
                     clip_int16=bool(np.any(np.abs(d[col][i0:j]) >= 32767)))
        if 'qpIter' in d and r['buildID'].startswith('M'): e['qp'] = float(d['qpIter'][i0:j].max())
        out.append(e)
os.makedirs('analysis/out', exist_ok=True); json.dump(out, open('analysis/out/push_metrics.json', 'w'), indent=0)
print('pushes measured:', len(out), '| problems:', len(problems)); [print('  ', p) for p in problems]

main = [e for e in out if not e['excluded'] and e['outcome'] in ('held', 'dropped')]
bins = [(0, 40), (40, 70), (70, 100), (100, 999)]
med = lambda v: f"{np.median(v):.0f}" if len(v) else '-'
pct = lambda v: f"{100*np.median(v):.0f} %" if len(v) else '-'
print(f"\nMain set: {len(main)} pushes (excluded: {sum(e['excluded'] for e in out)}, of which rule_drop_recovered scored as dropped: {sum(e.get('rdr', False) for e in out)})")
for c in ['L1', 'L2', 'M2', 'M3', 'N1']:
    E = [e for e in main if e['ctrl'] == c]
    if not E: continue
    H = [e for e in E if e['outcome'] == 'held']; D = [e for e in E if e['outcome'] == 'dropped']
    print(f"\n{c}: {len(E)} pushes, held {len(H)}, dropped {len(D)} | strongest held {max([abs(e['S']) for e in H] or [0]):.0f}, weakest dropped {min([abs(e['S']) for e in D] or [0]):.0f} deg/s"
          + (f" | int16-clipped command in {sum(e.get('clip_int16', False) for e in E)} pushes" if c.startswith('L') else f" | qpIter max {max(e.get('qp', 0) for e in E):.0f}"))
    print(f"   {'|strength| deg/s':>17s} {'n':>3s} {'held':>5s} {'peak|x| mm':>11s} {'cmd >10 m/s2':>13s} {'peak cmd m/s2':>14s}")
    for lo, hi in bins:
        B = [e for e in E if lo <= abs(e['S']) < hi]
        if B: print(f"   {f'{lo}-{hi if hi<999 else chr(8734)}':>17s} {len(B):3d} {sum(e['outcome']=='held' for e in B):5d} {med([e['peak_x'] for e in B]):>11s} {pct([e['over10'] for e in B if 'over10' in e]):>13s} {med([e['peak_a'] for e in B if 'peak_a' in e]):>14s}")
    print(f"   held: peak|x| {med([e['peak_x'] for e in H])} mm, cmd>10 {pct([e['over10'] for e in H if 'over10' in e])} | dropped: peak|x| {med([e['peak_x'] for e in D])} mm, cmd>10 {pct([e['over10'] for e in D if 'over10' in e])}")
