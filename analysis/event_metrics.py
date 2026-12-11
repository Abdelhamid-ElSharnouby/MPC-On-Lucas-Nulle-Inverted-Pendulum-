"""Per-event metrics for test C catches (incl. re-catches in push files): peak |x|, margin to the
150 mm drop limit, time at the +-10 m/s^2 command limit, peak command, qpIter.
Events and their recoverable/held labels come from test_c_counts.py (analysis/out/test_c_events.json).
Command column: aLQR for L*, aMPC for M*, aNN for N1 (missing in N1 r9-r14). Units: Pos mm, commands x100.
Run from the repo root after test_c_counts.py:  python analysis/event_metrics.py"""
import json, glob, os, sys, numpy as np, collections
sys.path.insert(0, 'analysis'); from lnload import load
CH = ['Time','aLQR','aMPC','aNN','x_dot','phi_dot','Balance','Phi','Pos','qpIter']
events = json.load(open(sys.argv[1] if len(sys.argv) > 1 else 'analysis/out/test_c_events.json'))
cmdcol = {'L1':'aLQR','L2':'aLQR','M1':'aMPC','M2':'aMPC','M3':'aMPC','N1':'aNN'}
def fpath(e):
    t = {'C':'C_catch','D':'D_push'}[e['test']]
    return f"data/{e['date']}/{e['ctrl']}_{t}_r{e['run']}.csv"
def detect(d):
    b = d['Balance'] > 50
    ev = []
    if b[0]: ev.append((0, True))
    for i in range(1, len(b)):
        if b[i] and not b[i-1]: ev.append((i, False))
    out = []
    for i, pre in ev:
        j = i
        while j < len(b) and b[j]: j += 1
        out.append(dict(i=i, j=j, prewin=pre))
    return out
rows = []; bad = []
byfile = collections.defaultdict(list)
for e in events:
    if e['test'] in ('C','D') and e['out'] not in ('no_catch',) and e['src'] != 'C24trig' and not (e['out'] == 'held_unclassified'):
        byfile[fpath(e)].append(e)
for f, evs in byfile.items():
    if not os.path.exists(f): bad.append((f,'missing')); continue
    d = load(f, CH); t = d['Time']; dt = np.median(np.diff(t))
    det = detect(d)
    if evs[0]['src'] == 'C':
        cand = [det, [x for x in det if not x['prewin']]]
        m = [c for c in cand if len(c) == len(evs)]
        if not m: bad.append((f, f'{len(evs)} labels vs {len(det)} detected')); continue
        pairs = list(zip(m[0], evs))
    else:   # push file: the logged re-catch = last catch with pre-catch data
        nz = [x for x in det if not x['prewin']]
        if not nz: bad.append((f,'no recatch')); continue
        pairs = [(nz[-1], evs[0])] if evs[0]['ev'] in ('rc',) else [(nz[0], evs[0])]
    col = cmdcol[evs[0]['ctrl']]
    for x, e in pairs:
        i, j = x['i'], x['j']
        pos = np.abs(d['Pos'][i:j]) if j > i else np.array([0.])
        r = dict(ctrl=e['ctrl'], tag=e['tag'], date=e['date'], run=e['run'], ev=e['ev'], rec=e['rec'], out=e['out'],
                 peak_x=float(pos.max()), margin=150 - float(pos.max()), dur=(j - i) * dt)
        if col in d:
            a = np.abs(d[col][i:j]) / 100.0
            r['sat'] = float(np.mean(a >= 9.9)); r['peak_a'] = float(a.max()); r['over10'] = float(np.mean(a > 10.05))
        else: r['sat'] = r['peak_a'] = r['over10'] = None
        if 'qpIter' in d and e['ctrl'].startswith('M'): r['qp'] = float(d['qpIter'][i:j].max())
        rows.append(r)
json.dump(rows, open('analysis/out/test_c_event_metrics.json','w'), indent=0)
print('events with metrics:', len(rows), '| problems:', len(bad)); [print('  ', b) for b in bad]

# ---- summary table (recoverable events with known outcome, pooled from 25 Nov) ----
def ok(r): return r['rec'] in (True, 'assumed') and r['date'] != '2026-11-24' and r['out'][:4] in ('held', 'drop')
def iqr(v): v = np.array(v, float); return f"{np.median(v):.0f} [{np.percentile(v,25):.0f}-{np.percentile(v,75):.0f}]" if len(v) else '-'
print(f"{'ctrl':10s} {'n':>3s}  {'peak|x| held mm':>16s}  {'min margin held':>15s}  {'drops near track':>16s}  {'on-time >10 m/s2 (drops/held)':>30s}  qpIter max")
for tag, c in [('campaign-1','L1'),('campaign-1','L2'),('campaign-1','M2'),('campaign-1','M3'),('campaign-2','N1'),('campaign-2','M3')]:
    S = [r for r in rows if r['ctrl'] == c and r['tag'] == tag and ok(r)]
    H = [r for r in S if r['out'].startswith('held')]; D = [r for r in S if r['out'].startswith('drop')]
    o = lambda X: f"{100*np.median([r['over10'] for r in X if r['over10'] is not None]):.0f} %" if [r for r in X if r['over10'] is not None] else '-'
    qp = max((r.get('qp') or 0) for r in S) if c.startswith('M') else '-'
    print(f"{c+' ('+tag[-1]+')':10s} {len(S):3d}  {iqr([r['peak_x'] for r in H]):>16s}  {min(r['margin'] for r in H):15.0f}  {str(sum(r['peak_x']>=130 for r in D))+' / '+str(len(D)):>16s}  {o(D)+' / '+o(H):>30s}  {qp}")
