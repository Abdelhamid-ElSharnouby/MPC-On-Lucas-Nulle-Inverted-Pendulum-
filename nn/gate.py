"""Run the simulation gate (GATE.md) for V1+ and optionally a network.
Usage: python gate.py [--net models/net_v1.npz] [--out results/gate_v1.json]"""
import argparse
import json
import os

import numpy as np

import common as c


def run(ctrl):
    rng = np.random.default_rng(90001)
    states = [c.catch_state(rng) for _ in range(20)]
    catches = []
    for i, s in enumerate(states):
        o = c.simulate(ctrl, s, T=3.0, seed=90100 + i)
        catches.append({'state': np.round(s, 5).tolist(), 'held': o['dropped'] is None,
                        'peak_x_mm': float(1000 * np.max(np.abs(o['traj']['x']))),
                        'max_abs_a': float(np.max(np.abs(o['a'])))})
    steps = []
    for k in range(5):
        o = c.simulate(ctrl, [-0.1, 0, 0, 0], T=4.0, r_of_t=c.step_ref(-0.1, 0.1, 0.5), seed=90200 + k)
        steps.append({'held': o['dropped'] is None,
                      'peak_x_mm': float(1000 * np.max(np.abs(o['traj']['x']))),
                      'max_xdot': float(np.max(np.abs(o['traj']['xd'])))})
    return {'catches': catches, 'n_held': sum(x['held'] for x in catches), 'steps': steps}


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--net', default=None)
    ap.add_argument('--out', default='results/gate.json')
    a = ap.parse_args()
    os.makedirs(os.path.dirname(a.out) or '.', exist_ok=True)
    res = {'V1+': run(c.v1plus_ctrl(c.make_v1plus()))}
    if a.net:
        res['net'] = run(c.NumpyNet(a.net))
        v, n = res['V1+'], res['net']
        res['pass_catches'] = n['n_held'] >= v['n_held'] - 1
        res['pass_step'] = all(s1['held'] == s2['held'] for s1, s2 in zip(v['steps'], n['steps']))
        res['pass'] = res['pass_catches'] and res['pass_step']
    json.dump(res, open(a.out, 'w'), indent=1)
    for k in ('V1+', 'net'):
        if k in res:
            print(f"{k}: catches held {res[k]['n_held']}/20, step held "
                  f"{[s['held'] for s in res[k]['steps']]}")
    if 'pass' in res:
        print('PASS' if res['pass'] else 'FAIL', '| catches', res['pass_catches'], '| step', res['pass_step'])
