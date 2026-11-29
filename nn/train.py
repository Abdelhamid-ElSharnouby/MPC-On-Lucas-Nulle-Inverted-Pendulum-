"""Train the network that imitates V1+ (control head only). NumPy only.

Follows the training loop of Diaz-Romero et al. 2026 (code/training/red_eventos.py, Zenodo
10.5281/zenodo.23679146): split by episode, z-score input normalization from the training split
(kept when fine-tuning), AdamW (decoupled weight decay), CosineAnnealingLR stepped per epoch,
mini-batches of 4096, early stopping on the validation loss, best validation weights kept.
Architecture as their control path (ReLU hidden layers, tanh output), scaled down for the
F28335: 5 -> H -> H -> 1, output a = 10 * tanh(.), so the command can never exceed +-10 m/s^2.

Deviations (stated in README):
  * NumPy instead of PyTorch (PyTorch could not be installed in the VM that ran this; the
    optimizer, schedule and init are written out below with PyTorch's formulas and defaults).
  * No trigger/state heads, no event or hold losses: V1+ updates every 10 ms.
  * Loss = MSE on a/10. More epochs than their 40, because our dataset is ~10x smaller.

Usage: python train.py --data data/teacher.npz --out models/net_v1 [--init models/net_v1]
"""
import argparse
import json
import os

import numpy as np

AMAX = 10.0


def features(Z, r):
    return np.stack([Z[:, 0], Z[:, 0] - r, Z[:, 1], Z[:, 2], Z[:, 3]], 1)


def load(paths):
    d = [np.load(p) for p in paths]
    Z = np.concatenate([x['Z'] for x in d]); r = np.concatenate([x['r'] for x in d])
    a = np.concatenate([x['a'] for x in d]); ep = np.concatenate([x['ep'] for x in d])
    ok = a != 0.0          # exact 0.0 = lnsim fallback when osqp found no solution (step A)
    print(f'dropped {int((~ok).sum())} unsolved teacher labels of {len(a)}')
    return features(Z[ok], r[ok]), a[ok] / AMAX, ep[ok]


def init_params(H, rng, n_in=5):
    """PyTorch nn.Linear default: W, b ~ U(-1/sqrt(fan_in), 1/sqrt(fan_in))."""
    P = {}
    for i, (fi, fo) in enumerate([(n_in, H), (H, H), (H, 1)]):
        k = 1 / np.sqrt(fi)
        P[f'W{i}'] = rng.uniform(-k, k, (fo, fi)); P[f'b{i}'] = rng.uniform(-k, k, fo)
    return P


def forward(P, X):
    h1 = np.maximum(X @ P['W0'].T + P['b0'], 0)
    h2 = np.maximum(h1 @ P['W1'].T + P['b1'], 0)
    y = np.tanh(h2 @ P['W2'].T + P['b2'])[:, 0]
    return y, (h1, h2)


def loss_grad(P, X, t):
    y, (h1, h2) = forward(P, X)
    n = len(t); e = y - t
    dz3 = (2 / n) * e * (1 - y**2)
    G = {'W2': dz3[None, :] @ h2, 'b2': np.array([dz3.sum()])}
    d2 = (dz3[:, None] * P['W2']) * (h2 > 0)
    G['W1'] = d2.T @ h1; G['b1'] = d2.sum(0)
    d1 = (d2 @ P['W1']) * (h1 > 0)
    G['W0'] = d1.T @ X; G['b0'] = d1.sum(0)
    return float((e**2).mean()), G


class AdamW:
    """torch.optim.AdamW defaults: betas (0.9, 0.999), eps 1e-8, decoupled weight decay."""
    def __init__(self, P, lr, wd):
        self.lr, self.wd, self.t = lr, wd, 0
        self.m = {k: np.zeros_like(v) for k, v in P.items()}
        self.v = {k: np.zeros_like(v) for k, v in P.items()}

    def step(self, P, G):
        self.t += 1; b1, b2 = 0.9, 0.999
        for k in P:
            P[k] *= 1 - self.lr * self.wd
            self.m[k] = b1 * self.m[k] + (1 - b1) * G[k]
            self.v[k] = b2 * self.v[k] + (1 - b2) * G[k]**2
            mh = self.m[k] / (1 - b1**self.t); vh = self.v[k] / (1 - b2**self.t)
            P[k] -= self.lr * mh / (np.sqrt(vh) + 1e-8)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', nargs='+', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--init', default=None)
    ap.add_argument('--hidden', type=int, default=32)
    ap.add_argument('--epochs', type=int, default=300)
    ap.add_argument('--patience', type=int, default=30)
    ap.add_argument('--lr', type=float, default=1e-3)
    ap.add_argument('--wd', type=float, default=1e-3)
    ap.add_argument('--batch', type=int, default=4096)
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    X, y, ep = load(a.data)
    ids = np.unique(ep); rng.shuffle(ids)
    nv = max(1, len(ids) // 10)
    va_ids, te_ids, tr_ids = ids[:nv], ids[nv:2 * nv], ids[2 * nv:]
    m_tr, m_va, m_te = np.isin(ep, tr_ids), np.isin(ep, va_ids), np.isin(ep, te_ids)
    if a.init:
        d0 = np.load(a.init + '.npz')
        mu, sd = d0['mu'], d0['sd']
        P = {k: d0[k].astype(float) for k in ('W0', 'b0', 'W1', 'b1', 'W2', 'b2')}
        H = P['W0'].shape[0]
    else:
        mu, sd, H = X[m_tr].mean(0), X[m_tr].std(0) + 1e-8, a.hidden
        P = init_params(H, rng)
    N = lambda m: (X[m] - mu) / sd
    Xtr, ytr, Xva, yva, Xte, yte = N(m_tr), y[m_tr], N(m_va), y[m_va], N(m_te), y[m_te]
    opt = AdamW(P, a.lr, a.wd)
    best, bad, log = np.inf, 0, []
    for e in range(1, a.epochs + 1):
        opt.lr = 0.5 * a.lr * (1 + np.cos(np.pi * (e - 1) / a.epochs))     # cosine, per epoch
        perm = rng.permutation(len(Xtr)); tl = 0.0
        for i in range(0, len(Xtr), a.batch):
            idx = perm[i:i + a.batch]
            l, G = loss_grad(P, Xtr[idx], ytr[idx]); opt.step(P, G); tl += l * len(idx)
        vl = float(((forward(P, Xva)[0] - yva) ** 2).mean())
        log.append((e, tl / len(Xtr), vl))
        if vl < best - 1e-12:
            best, bad = vl, 0; best_P = {k: v.copy() for k, v in P.items()}
        else:
            bad += 1
            if bad >= a.patience:
                break
    P = best_P
    rm = lambda xx, yy: float(AMAX * np.sqrt(((forward(P, xx)[0] - yy) ** 2).mean()))
    stats = {'epochs_run': e, 'n_train': int(m_tr.sum()), 'n_val': int(m_va.sum()),
             'n_test': int(m_te.sum()), 'rmse_train': rm(Xtr, ytr), 'rmse_val': rm(Xva, yva),
             'rmse_test': rm(Xte, yte), 'hidden': H,
             'params': int(sum(v.size for v in P.values())), 'data': a.data, 'init': a.init}
    os.makedirs(os.path.dirname(a.out) or '.', exist_ok=True)
    np.savez(a.out + '.npz', **{k: v.astype(np.float32) for k, v in P.items()},
             mu=mu.astype(np.float32), sd=sd.astype(np.float32), amax=AMAX)
    json.dump({'stats': stats, 'args': vars(a), 'log': log,
               'split': {'train': tr_ids.tolist(), 'val': va_ids.tolist(), 'test': te_ids.tolist()}},
              open(a.out + '_log.json', 'w'))
    print(json.dumps(stats))
