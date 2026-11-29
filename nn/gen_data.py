"""Generate teacher (Stage-2-like) or DAgger episodes in lnsim.

Teacher mode : V1+ drives, its moves are the labels (Diaz-Romero 2026, Stage 2).
DAgger mode  : the network drives (beta = 0, as in their controller_dagger_secloc.py), V1+ is
               evaluated on the same controller input z at every 10 ms call and gives the label
               (their Stage 3). Labels are V1+(z), z = clamped observer state, because the network
               replaces V1+ at exactly that point of the lab model.

Scenarios (training seeds < 90000; gate seeds 900xx are never used):
  catch : catch state with |xi| < 3.0 and |xdot| < 0.3 (wider than the recoverable rule, so the
          data also covers states just outside it), r = 0, 3 s
  step  : balanced at x0 = r0 ~ U(-0.1, 0.1), step to r1 ~ U(-0.1, 0.1) at t ~ U(0.3, 1.0) s, 4 s
Usage: python gen_data.py --mode teacher --n-catch 300 --n-step 200 --seed 1000 --out data/teacher.npz
       python gen_data.py --mode dagger --net models/net_v1.npz --n-catch 150 --n-step 50 --seed 2000 --out data/dagger1.npz
"""
import argparse
import os
import time
from multiprocessing import Pool

import numpy as np

import common as c

_NET = None
_MODE = None


def _init(mode, net):
    global _NET, _MODE, _TEACH
    _MODE = mode
    _TEACH = c.v1plus_ctrl(c.make_v1plus())
    _NET = c.NumpyNet(net) if net else None


def episode(args):
    ep, kind, seed = args
    f0 = c.FAILS[0]
    rng = np.random.default_rng(seed)
    if kind == 'catch':
        x0 = c.catch_state(rng, xi_max=3.0, xd_max=0.3); T = 3.0; rf = lambda t: 0.0
    else:
        r0, r1 = rng.uniform(-0.1, 0.1, 2); ts = rng.uniform(0.3, 1.0)
        x0 = np.array([r0, 0, 0, 0]); T = 4.0; rf = c.step_ref(r0, r1, ts)
    if _MODE == 'teacher':
        o = c.simulate(_TEACH, x0, T=T, r_of_t=rf, teacher=None, seed=seed)
        o['a_teacher'] = o['a']
    else:
        o = c.simulate(_NET, x0, T=T, r_of_t=rf, teacher=_TEACH, seed=seed)
    n = len(o['a'])
    return {'ep': np.full(n, ep), 'Z': np.stack([o['z0'], o['z1'], o['z2'], o['z3']], 1),
            'r': o['r'], 'a': o['a_teacher'], 'a_applied': o['a'],
            'dropped': o['dropped'] is not None, 'kind': kind, 'fails': c.FAILS[0] - f0}


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=['teacher', 'dagger'], required=True)
    ap.add_argument('--net', default=None)
    ap.add_argument('--n-catch', type=int, default=300)
    ap.add_argument('--n-step', type=int, default=200)
    ap.add_argument('--seed', type=int, default=1000)
    ap.add_argument('--ep-offset', type=int, default=0, help='episode ids start here (unique across files)')
    ap.add_argument('--out', required=True)
    ap.add_argument('--workers', type=int, default=2)
    a = ap.parse_args()
    assert a.seed + a.n_catch + a.n_step < 90000
    if a.mode == "dagger":
        c.NumpyNet(a.net)   # fail here, not inside the worker pool
    jobs = [(a.ep_offset + i, 'catch', a.seed + i) for i in range(a.n_catch)]
    jobs += [(a.ep_offset + a.n_catch + i, 'step', a.seed + a.n_catch + i) for i in range(a.n_step)]
    t0 = time.time()
    with Pool(a.workers, initializer=_init, initargs=(a.mode, a.net)) as p:
        res = p.map(episode, jobs, chunksize=4)
    os.makedirs(os.path.dirname(a.out) or '.', exist_ok=True)
    cat = {k: np.concatenate([r[k] for r in res]) for k in ('ep', 'Z', 'r', 'a', 'a_applied')}
    np.savez_compressed(a.out, **cat, dropped=np.array([r['dropped'] for r in res]),
                        kinds=np.array([r['kind'] for r in res]))
    nd = sum(r['dropped'] for r in res)
    print(f"{a.mode}: {len(jobs)} episodes, {len(cat['a'])} samples, {nd} dropped, "
          f"{sum(r['fails'] for r in res)} unsolved V1+ calls, {time.time() - t0:.0f} s -> {a.out}")
