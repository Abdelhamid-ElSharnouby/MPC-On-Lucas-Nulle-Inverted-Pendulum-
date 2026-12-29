"""Was a limit of the MPC active? Large steps of test B and scored catches of M2 and M3.
Feeds Section 5.2 (large step), Section 5.7.1 and Table 5.9 (31 of 38 catches of M3).

Large step: from the first sample with the set-point at +100 mm to the drop or the end of the file.
Catch: all samples with Balance on, from the catch on (events from analysis/out/res_catch_detail.json).
Active: the solver needed more than one iteration, or the command reached 10 m/s^2 (>= 9.95), in at least one sample.
Check of the large step: a single iteration is no strict proof. The unconstrained plan of M3 is therefore calculated
  from every recorded state (lnsim.py). If it stays inside +-10 m/s^2 and +-0.15 m, no constraint can be active.
Limit: the scope samples every 25 ms and the MPC solves every 10 ms, so not every solve is recorded.
Run from the repo root, after res_catch_detail.py:  python analysis/res_active_limits.py"""
import glob, json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from lnload import load
CH = ['Time', 'aLQR', 'aMPC', 'x_dot', 'phi_dot', 'Balance', 'Phi', 'Pos', '_Set_Pos', 'qpIter']

print('=== Large step, -100 -> +100 mm ===')
steps = sorted(glob.glob('data/*/*_B_m100p100_r*.csv'))
for f in steps:
    d = load(f, CH); c = os.path.basename(f)[:2]; on = d['Balance'] > 50
    i = j = int(np.argmax(d['_Set_Pos'] == 100))
    while j < len(on) and on[j] and d['_Set_Pos'][j] == 100: j += 1
    a = np.abs(d['aLQR' if c[0] == 'L' else 'aMPC'][i:j])/100; q = d['qpIter'][i:j]
    it = f' | iterations max {q.max():.0f}, more than one in {int((q > 1).sum())}' if c[0] == 'M' else ''
    print(f'{os.path.basename(f)[:-4]}: {j-i} samples | largest command {a.max():.2f} m/s2, above 10 in {int((a > 10.05).sum())}{it}')

print('\n=== Large step, M3: unconstrained plan at every recorded state ===')
try:
    from lnsim import MPC
    M = MPC([2000, 0, 1000], xLim=0.15, vLim=None); K = np.linalg.solve(M.H, M.Fx)
    for f in [s for s in steps if os.path.basename(s).startswith('M3')]:
        d = load(f, CH); U, X = [], []
        for k in range(len(d['Time'])):
            x = np.array([d['Pos'][k]/1e3, np.clip(d['x_dot'][k]/1e3, -0.5, 0.5), np.deg2rad(d['Phi'][k]), np.deg2rad(d['phi_dot'][k])])
            z = -K @ (x - np.array([d['_Set_Pos'][k]/1e3, 0, 0, 0]))
            U.append(np.abs(z).max()); X.append(max(abs((M.Phi[n] @ x + M.G[n] @ z)[0]) for n in range(M.Np)))
        print(f'{os.path.basename(f)[:-4]}: largest planned command {max(U):.2f} m/s2, largest predicted position {max(X):.3f} m')
except ImportError as e: print('skipped:', e)

print('\n=== Scored catches ===')
p = 'analysis/out/res_catch_detail.json'
for name, ev in (json.load(open(p))['catches'].items() if os.path.exists(p) else ()):
    if name.split()[-1][0] != 'M': continue
    n1 = n2 = n12 = 0
    for e in ev:
        d = load(e['file'], CH); i = j = int(np.argmin(np.abs(d['Time'] - e['t0']))); on = d['Balance'] > 50
        while j < len(on) and on[j]: j += 1
        j = max(j, i+1); a = bool((d['qpIter'][i:j] > 1).any()); b = bool((np.abs(d['aMPC'][i:j])/100 >= 9.95).any())
        n1 += a; n2 += b; n12 += a or b
    print(f'{name}: limit active in {n12} of {len(ev)} (more than one iteration {n1}, command at the limit {n2})')
