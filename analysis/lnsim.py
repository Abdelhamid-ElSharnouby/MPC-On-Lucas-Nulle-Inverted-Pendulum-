"""Replica of the A62 MPC setup (course model + MPC block) for quick what-if studies.

Plant: nonlinear pendulum on cart, drive = speed loop (y1 -> v_ref sat 0.5, PI 100/30, accel sat 10).
Control-Routine at fISR: course v_set integrator (a -> v_set, reset at catch), y1 = 20 v_set.
Controllers: LQR (every ISR call) or MPC (every nMPC-th call, held).
"""
import numpy as np
import scipy.linalg as sla
import scipy.sparse as sp
import osqp

m, g, l = 0.3, 9.81, 0.165
I = m * l**2 / 3
J = I + m * l**2
w2 = m * g * l / J          # 44.59
bb = m * l / J              # 4.545
fr = 0.3
A = np.array([[0, 1, 0, 0], [0, 0, 0, 0], [0, 0, 0, 1], [0, 0, w2, 0]], float)
B = np.array([[0], [1], [0], [bb]], float)


def lqr_c(q, r=1.0):
    Q = np.diag([q[0], q[1], q[2], 0.0])
    P = sla.solve_continuous_are(A, B, Q, np.array([[r]]))
    return (B.T @ P / r).ravel()


K_COURSE = lqr_c([1000, 0, 1000])


def c2d(Ts):
    M = np.zeros((5, 5)); M[:4, :4] = A; M[:4, 4:] = B
    E = sla.expm(M * Ts)
    return E[:4, :4], E[:4, 4:]


class MPC:
    """Condensed MPC equivalent to the toolbox design in Calculations.m Step 5.
    cost = sum_{k=1}^{Np-1} e_k' Qd e_k + e_Np' P e_Np + sum_{k=0}^{Np-1} Rd u_k^2 + rho*eps^2
    moves: blocking vector (Nc=5 -> [1 1 1 1 Np-4]).
    soft |x|<=xLim (+0.3 eps), |xdot|<=vLim (+1 eps) on steps xFrom..Np; |u|<=10 hard.
    """

    def __init__(self, q, Ts=0.01, Np=20, moves=None, xLim=0.15, vLim=0.5, xFrom=1,
                 rho=1e5, umax=10.0, du=0.0):
        self.Ts, self.Np = Ts, Np
        Ad, Bd = c2d(Ts)
        self.Ad, self.Bd = Ad, Bd
        if moves is None:
            moves = [1, 1, 1, 1, Np - 4]
        moves = list(moves)
        assert sum(moves) == Np
        nc = len(moves)
        Mb = np.zeros((Np, nc)); k = 0
        for j, n in enumerate(moves):
            Mb[k:k + n, j] = 1; k += n
        Qd = np.diag([q[0], q[1], q[2], 0.0]) / 90; Rd = 1 / 90
        P = sla.solve_discrete_are(Ad, Bd, Qd, np.array([[Rd]]))
        # prediction x_k = Phi_k x0 + Gam_k u
        Phi = np.zeros((Np, 4, 4)); Gam = np.zeros((Np, 4, Np))
        Ak = np.eye(4)
        for k in range(Np):
            Ak = Ad @ Ak; Phi[k] = Ak
            for j in range(k + 1):
                Gam[k, :, j] = (np.linalg.matrix_power(Ad, k - j) @ Bd).ravel()
        G = Gam @ Mb                       # Np x 4 x nc
        self.Phi, self.G = Phi, G
        H = np.zeros((nc, nc)); self.Fx = np.zeros((nc, 4))
        for k in range(Np):
            W = P if k == Np - 1 else Qd
            H += G[k].T @ W @ G[k]
            self.Fx += G[k].T @ W @ Phi[k]
        self.Wlist = [P if k == Np - 1 else Qd for k in range(Np)]
        H += Rd * Mb.T @ Mb
        if du > 0:   # move-rate weight on consecutive (blocked) moves, ignore u_prev for simplicity
            D = np.eye(nc) - np.eye(nc, k=-1); D[0, :] = 0
            H += (du**2 / 90) * D.T @ D
        self.H = H
        nz = nc + 1
        Hf = np.zeros((nz, nz)); Hf[:nc, :nc] = H; Hf[nc, nc] = rho
        self.nc, self.nz = nc, nz
        # constraints
        rows = []; self.cinfo = []
        rows.append(np.hstack([np.eye(nc), np.zeros((nc, 1))]))
        self.cinfo.append(('u', None))
        steps = list(range(xFrom - 1, Np))
        for (idx, lim, sc) in [(0, xLim, 0.3), (1, vLim, 1.0)]:
            if lim is None or not np.isfinite(lim):
                continue
            Gi = np.array([G[k][idx] for k in steps])         # ns x nc
            # y - sc*eps <= lim   and  y + sc*eps >= -lim
            rows.append(np.hstack([Gi, -sc * np.ones((len(steps), 1))]))
            rows.append(np.hstack([Gi, sc * np.ones((len(steps), 1))]))
            self.cinfo.append(('hi', (idx, lim, steps)))
            self.cinfo.append(('lo', (idx, lim, steps)))
        rows.append(np.hstack([np.zeros((1, nc)), np.ones((1, 1))]))
        self.cinfo.append(('eps', None))
        Ac = np.vstack(rows)
        self.Ac = Ac; self.umax = umax
        self.prob = osqp.OSQP()
        l0, u0 = self._bounds(np.zeros(4))
        # osqp >= 1.0 renamed 'polish' to 'polishing'; omit it (default off) to work with both
        self.prob.setup(P=sp.csc_matrix(np.triu(2 * Hf)), q=np.zeros(nz), A=sp.csc_matrix(Ac),
                        l=l0, u=u0, verbose=False, eps_abs=1e-7, eps_rel=1e-7,
                        max_iter=20000)
        self.P = P; self.Qd = Qd; self.Rd = Rd

    def gain(self):
        """First-move gain of the UNCONSTRAINED problem: u0 = -K e0."""
        return np.linalg.solve(self.H, self.Fx)[0]

    def _bounds(self, x0):
        lo, hi = [], []
        for kind, info in self.cinfo:
            if kind == 'u':
                lo.append(-self.umax * np.ones(self.nc)); hi.append(self.umax * np.ones(self.nc))
            elif kind == 'hi':
                idx, lim, steps = info
                free = np.array([(self.Phi[k] @ x0)[idx] for k in steps])
                lo.append(-np.inf * np.ones(len(steps))); hi.append(lim - free)
            elif kind == 'lo':
                idx, lim, steps = info
                free = np.array([(self.Phi[k] @ x0)[idx] for k in steps])
                lo.append(-lim - free); hi.append(np.inf * np.ones(len(steps)))
            elif kind == 'eps':
                lo.append([0.0]); hi.append([np.inf])
        return np.concatenate(lo), np.concatenate(hi)

    def move(self, x0, r):
        xr = np.array([r, 0, 0, 0])
        e0 = x0 - xr
        # predicted error: e_k = Phi_k e0 + G u (since A xr = xr for x-ref: A*[r,0,0,0] = [r,0,0,0])
        qv = np.zeros(self.nz)
        qv[:self.nc] = 2 * self.Fx @ e0
        lo, hi = self._bounds(x0)
        self.prob.update(q=qv, l=lo, u=hi)
        res = self.prob.solve()
        z = res.x
        if z is None or res.info.status_val not in (1, 2):
            return 0.0, -1
        return float(z[0]), res.info.iter


def simulate(ctrl, x0, T=4.0, r_of_t=lambda t: 0.0, fISR=500, nMPC=5, aw=False,
             dt=1 / 4000, delay_steps=0, phi_off=0.0, l_scale=1.0, events=(),
             obs=False, d_amax=10.0, d_P=100.0, d_lag=0.0):
    """ctrl: ('lqr', K) or ('mpc', MPC object).  x0 = [x, xd, phi, phid].
    events: list of (t, dphid) impulses added to phid at time t (pushes)."""
    lp = l * l_scale; Ip = m * lp**2 / 3; Jp = Ip + m * lp**2
    x, xd, ph, phd = map(float, x0)
    vset = 0.0; iI = 0.0
    a_cmd = 0.0; cnt = 0; aHold = 0.0
    nsub = int(round(1 / (fISR * dt)))
    N = int(round(T / dt))
    log = {k: [] for k in ['t', 'x', 'xd', 'phi', 'phid', 'a', 'vset', 'acart']}
    hist = []
    dropped = None
    ev = sorted(events); evi = 0
    Tisr = 1 / fISR
    if obs:
        from scipy.signal import place_poles
        Cm = np.array([[1, 0, 0, 0], [0, 0, 1, 0]], float)
        Lo = place_poles(A.T, Cm.T, [-200, -205, -210, -215]).gain_matrix.T
        xh = np.array([x, xd, ph, phd]); vm = xd; im = 0.0
    alag = 0.0
    for n in range(N):
        t = n * dt
        while evi < len(ev) and t >= ev[evi][0]:
            phd += ev[evi][1]; evi += 1
        if n % nsub == 0:
            meas = np.array([x, xd, ph + phi_off, phd])
            if obs:   # course observer: internal drive model + Luenberger on (x, phi)
                vr = max(-0.5, min(0.5, vset)); em = vr - vm
                am = max(-10, min(10, 100 * em + 30 * im)); im += em * Tisr; vm += am * Tisr
                y = np.array([x, ph + phi_off])
                xh = xh + Tisr * (A @ xh + B.ravel() * am + Lo @ (y - Cm @ xh))
                meas = xh.copy()
            hist.append(meas)
            xm = hist[max(0, len(hist) - 1 - delay_steps)]
            r = r_of_t(t)
            if ctrl[0] == 'lqr':
                a_cmd = -ctrl[1][0] * (xm[0] - r) - ctrl[1][1:] @ xm[1:]
            else:
                if cnt == 0:
                    aHold, it = ctrl[1].move(xm, r)
                cnt = (cnt + 1) % nMPC
                a_cmd = aHold
            if aw:   # clip so v_set stays within +-0.5
                Tisr = 1 / fISR
                a_cmd = min(a_cmd, (0.5 - vset) / Tisr); a_cmd = max(a_cmd, (-0.5 - vset) / Tisr)
            vset += a_cmd / fISR
        vref = max(-0.5, min(0.5, vset))
        e = vref - xd
        u = d_P * e + 30 * iI
        ac0 = max(-d_amax, min(d_amax, u))
        if ac0 == u:
            iI += e * dt
        if d_lag > 0:
            alag += (ac0 - alag) * dt / d_lag; acart = alag
        else:
            acart = ac0
        # pendulum (phi=0 upright, sign convention of the linear model)
        phdd = (m * g * lp * np.sin(ph) + m * lp * acart * np.cos(ph) - Ip * fr * phd) / Jp
        xd += acart * dt; x += xd * dt
        phd += phdd * dt; ph += phd * dt
        if n % 8 == 0:
            for k, v in zip(log.keys(), [t, x, xd, ph, phd, a_cmd, vset, acart]):
                log[k].append(v)
        if dropped is None and (abs(ph) > np.deg2rad(20) or abs(x) > 0.15):
            dropped = t
            break
    out = {k: np.array(v) for k, v in log.items()}
    out['dropped'] = dropped
    return out


def metrics(o, r_final=0.0, t0=0.0):
    t = o['t']; x = o['x']; ph = o['phi']
    res = {'drop': o['dropped'] is not None}
    sel = t >= t0
    res['peak_x_mm'] = 1000 * np.max(np.abs(x[sel] - 0)) if sel.any() else np.nan

    def settle(sig, tol):
        bad = np.where(np.abs(sig) > tol)[0]
        if len(bad) == 0:
            return 0.0
        if bad[-1] == len(sig) - 1:
            return np.nan
        return t[bad[-1] + 1] - t0

    res['ts_x5'] = settle(np.where(sel, x - r_final, 0), 0.005)
    res['ts_phi1'] = settle(np.where(sel, ph, 0), np.deg2rad(1))
    res['a_rms'] = np.sqrt(np.mean(o['acart'][sel]**2))
    return res
