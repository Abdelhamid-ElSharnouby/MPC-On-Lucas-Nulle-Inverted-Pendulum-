"""Offline evaluation of a network against V1+ on an independent set (seeds 60000+, never used
for training, validation or the gate).

Open loop  : along V1+'s own closed-loop trajectories, compare the network's command with V1+'s,
             overall and split by region: 'free' (V1+ = its unconstrained linear law, no limit
             active), 'sat' (V1+ at +-10), 'soft' (V1+ bent by the soft x / xdot limits).
Closed loop: the same initial states and noise seeds run with V1+ and with the network:
             held rate (recoverable catches only), steps held, peak |x| and margin to 150 mm,
             time with |xdot| > 0.5 (true cart speed), fraction of commands at |a| >= 9.99.
Usage: python evaluate.py --net models/net_d2.npz --out results/eval_net_d2.json
"""
import argparse
import json
import os
from multiprocessing import Pool

import numpy as np

import common as c

N_CATCH, N_STEP, SEED0 = 60, 30, 60000
import os as _o
if _o.environ.get("EVAL_SMALL"): N_CATCH, N_STEP = 4, 12


def wilson(k, n, z=1.96):
    if n == 0:
        return [np.nan, np.nan]
    p = k / n; d = 1 + z * z / n
    cen = (p + z * z / (2 * n)) / d; h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return [cen - h, cen + h]


def cases():
    out = []
    for i in range(N_CATCH):
        rng = np.random.default_rng(SEED0 + i)
        out.append(('catch', c.catch_state(rng), 3.0, (0.0, 0.0, 0.0), SEED0 + i))
    for i in range(N_STEP):
        rng = np.random.default_rng(SEED0 + 1000 + i)
        if i < 10:
            r0, r1 = (-0.1, 0.1)               # the rig's pass/fail step
        else:
            r0, r1 = rng.uniform(-0.1, 0.1, 2)
        out.append(('step', np.array([r0, 0, 0, 0]), 4.0, (r0, r1, 0.5), SEED0 + 1000 + i))
    return out


def run(args):
    who, net, (kind, x0, T, (r0, r1, ts), seed) = args
    mpc = c.make_v1plus(); teach = c.v1plus_ctrl(mpc)
    ctrl = teach if who == 'V1+' else c.NumpyNet(net)
    o = c.simulate(ctrl, x0, T=T, r_of_t=c.step_ref(r0, r1, ts), teacher=teach, seed=seed)
    tr = o['traj']
    res = {'who': who, 'kind': kind, 'held': o['dropped'] is None,
           'peak_x': float(np.max(np.abs(tr['x']))),
           'frac_v_over': float(np.mean(np.abs(tr['xd']) > 0.5)),
           'frac_sat': float(np.mean(np.abs(o['a']) >= 9.99))}
    if who == 'V1+':     # open-loop data along V1+'s trajectory
        K = mpc.gain()
        E = np.stack([o['z0'] - o['r'], o['z1'], o['z2'], o['z3']], 1)
        res['ol'] = {'Z': np.stack([o['z0'], o['z1'], o['z2'], o['z3']], 1).tolist(),
                     'r': o['r'].tolist(), 'a': o['a'].tolist(), 'a_free': (-E @ K).tolist()}
    return res


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--net', required=True)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    cs = cases()
    with Pool(2) as p:
        R = p.map(run, [(w, a.net, cs_) for cs_ in cs for w in ('V1+', 'net')], chunksize=4)
    net = c.NumpyNet(a.net)
    # open loop by region
    Z = np.concatenate([np.array(r['ol']['Z']) for r in R if 'ol' in r])
    rr = np.concatenate([r['ol']['r'] for r in R if 'ol' in r])
    av = np.concatenate([r['ol']['a'] for r in R if 'ol' in r])
    af = np.concatenate([r['ol']['a_free'] for r in R if 'ol' in r])
    an = np.array([net(z, r_) for z, r_ in zip(Z, rr)])
    sat = np.abs(av) >= 9.99
    free = (~sat) & (np.abs(av - af) <= 0.1)
    soft = (~sat) & (~free)
    ol = {}
    for name, m in (('all', np.ones_like(sat)), ('free', free), ('sat', sat), ('soft', soft)):
        e = an[m] - av[m]
        ol[name] = {'n': int(m.sum()), 'rmse': float(np.sqrt(np.mean(e**2))) if m.any() else None,
                    'max_abs': float(np.max(np.abs(e))) if m.any() else None}
    # closed loop
    rec = [bool(np.abs(x0[3] + c.XI_GAIN * x0[2]) < 1.9 and abs(x0[1]) < 0.2)
           for (k, x0, *_ ) in cs if k == 'catch']
    cl = {}
    for who in ('V1+', 'net'):
        cat = [r for r in R if r['who'] == who and r['kind'] == 'catch']
        stp = [r for r in R if r['who'] == who and r['kind'] == 'step']
        k = sum(x['held'] for x, rc in zip(cat, rec) if rc); n = sum(rec)
        held_x = [x['peak_x'] for x in cat + stp if x['held']]
        cl[who] = {'catch_held': k, 'catch_n': n, 'catch_wilson95': wilson(k, n),
                   'step_pm100_held': sum(x['held'] for x in stp[:10]), 'step_pm100_n': 10,
                   'step_rand_held': sum(x['held'] for x in stp[10:]), 'step_rand_n': len(stp) - 10,
                   'peak_x_mm_max': 1000 * max(held_x), 'margin_mm_min': 150 - 1000 * max(held_x),
                   'frac_time_xdot_over_0p5': float(np.mean([x['frac_v_over'] for x in cat + stp])),
                   'frac_cmd_saturated': float(np.mean([x['frac_sat'] for x in cat + stp]))}
    pairs = list(zip([r for r in R if r['who'] == 'V1+'], [r for r in R if r['who'] == 'net']))
    cl['disagree_held'] = sum(p_['held'] != q['held'] for p_, q in pairs)
    out = {'net': a.net, 'open_loop': ol, 'closed_loop': cl,
           'n_cases': {'catch': N_CATCH, 'step': N_STEP}, 'seeds': [SEED0, SEED0 + 1000 + N_STEP]}
    os.makedirs(os.path.dirname(a.out) or '.', exist_ok=True)
    json.dump(out, open(a.out, 'w'), indent=1)
    print(json.dumps(out, indent=1))
