"""Agreement of the commands of N1 and M3 on the rig. Feeds Table 5.5.

Data: all test C files of campaign-2 that contain both commands (N1 r9-r14 have no aNN channel), all samples with
  Balance on, also from catches that are not scored. Both controllers receive the same state in the same call; one
  of them drives the cart, the other runs in the background.
Regions (each sample is in exactly one)
  at the limit         |aMPC| >= 9.9 m/s^2
  near the track end   |x| >= 130 mm and not at the limit
  other                all remaining samples
  The simulation (nn/results/eval_net_d2_m3.json, Table 3.9) separates the regions by whether a limit is active in
  the optimisation. This was not recorded on the rig, so only 'all' and 'at the limit' correspond directly.
Error = aNN - aMPC. Samples 25 ms apart are not independent, so no confidence intervals are given.
Run from the repo root:  python analysis/res_nn_agreement.py      Writes analysis/out/res_nn_agreement.json"""
import csv, json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from lnload import load

LIMIT, TRACK, EARLY, DT = 9.9, 130, 0.5, 0.025                          # m/s^2, mm, s, s
rows, files, missing = [], [], []
for r in csv.DictReader(open('log.csv', encoding='utf-8-sig')):
    if r['tag'] != 'campaign-2' or r['test'] != 'C': continue
    name = f"{r['buildID']}_C_catch_r{r['run']}"
    d = load(f"data/{r['date']}/{name}.csv", ['Time', 'aMPC', 'aNN', 'Balance', 'Phi', 'Pos', 'x_dot'])
    if 'aNN' not in d: missing.append(name); continue
    files.append(name); on = d['Balance'] > 50; since = np.inf           # catch before the file: time unknown
    for i in range(len(on)):
        if not on[i]: continue
        since = 0.0 if i and not on[i-1] else since + DT
        rows.append((name, float(d['Time'][i]), r['buildID'], d['aMPC'][i]/100, d['aNN'][i]/100, d['Pos'][i], d['Phi'][i], d['x_dot'][i]/1000, since))
drv = np.array([q[2] for q in rows]); M, N, X, since = (np.array([q[k] for q in rows], float) for k in (3, 4, 5, 8)); E = N - M
lim = np.abs(M) >= LIMIT; track = (np.abs(X) >= TRACK) & ~lim
regions = {'all': np.ones(len(M), bool), 'at the limit': lim, 'near the track end': track, 'other': ~lim & ~track,
           f'first {EARLY} s after a catch': since < EARLY, f'later than {EARLY} s': since >= EARLY}

def stats(m):
    if m.sum() < 3: return dict(n=int(m.sum()))
    return dict(n=int(m.sum()), rms=float(np.sqrt(np.mean(E[m]**2))), bias=float(E[m].mean()), p95=float(np.percentile(np.abs(E[m]), 95)), max=float(np.abs(E[m]).max()), corr=float(np.corrcoef(M[m], N[m])[0, 1]))
print(f'{len(files)} files with both commands, without aNN: {missing}\n'); res = {}
for lab, who in (('both builds', np.ones(len(M), bool)), ('N1 drives', drv == 'N1'), ('M3 drives', drv == 'M3')):
    print(f"=== {lab} ===\n   {'region':30s} {'samples':>7s} {'RMS':>6s} {'mean':>7s} {'95 %':>6s} {'largest':>8s} {'corr':>6s}   [m/s2]"); res[lab] = {}
    for name, m in regions.items():
        s = res[lab][name] = stats(m & who)
        print(f"   {name:30s} {s['n']:7d}" + (f" {s['rms']:6.3f} {s['bias']:+7.3f} {s['p95']:6.2f} {s['max']:8.2f} {s['corr']:6.3f}" if 'rms' in s else ''))
sim = json.load(open('nn/results/eval_net_d2_m3.json'))['open_loop']
print('\n=== Simulation (Table 3.9) ==='); [print(f"   {k:5s} n {v['n']:6d}, RMS {v['rmse']:.3f}, largest {v['max_abs']:.2f} m/s2") for k, v in sim.items()]
print('\n=== Largest differences on the rig (more than 1.5 m/s2) ==='); big = []
for k in np.argsort(-np.abs(E)):
    if abs(E[k]) <= 1.5: break
    q = rows[k]; big.append(dict(file=q[0], t=q[1], aMPC=q[3], aNN=q[4], x=float(q[5]), phi=float(q[6]), x_dot_observer=float(q[7])))
    print(f'   {q[0]} t {q[1]:.3f} s: M3 {q[3]:+.2f}, N1 {q[4]:+.2f}, x {q[5]:.0f} mm, phi {q[6]:.0f} deg')
lims = dict(n1_above_10=int((np.abs(N) > 10.0).sum()), n1_max=float(np.abs(N).max()), share_limit_m3=float(lim.mean()), share_limit_n1=float((np.abs(N) >= LIMIT).mean()), samples=len(N))
print(f"\nCommand limit: N1 above 10 m/s2 in {lims['n1_above_10']} of {len(N)} samples, largest {lims['n1_max']:.2f}; at the limit M3 {100*lims['share_limit_m3']:.1f} %, N1 {100*lims['share_limit_n1']:.1f} %")
os.makedirs('analysis/out', exist_ok=True)
json.dump(dict(settings=dict(limit=LIMIT, track=TRACK, early=EARLY), files=files, missing=missing, rig=res, simulation=sim, largest=big, limits=lims), open('analysis/out/res_nn_agreement.json', 'w'), indent=1)
print('\nSaved analysis/out/res_nn_agreement.json')
