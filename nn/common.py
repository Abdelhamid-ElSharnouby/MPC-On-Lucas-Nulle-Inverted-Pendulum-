"""Closed-loop simulation for the NN imitation of the MPC teacher (M3 from 7 Dec 2026; M2 = V1+ in the
30 Nov run, commit 3dfc45a), built on analysis/lnsim.py.

Same plant, drive, course v_set integrator and course observer as lnsim.simulate(obs=True),
with three additions that match the lab build (tag campaign-1):
  * vClamp: observer speed clamped to +-0.5 m/s in front of the controller (both controllers).
  * sensor emulation (Diaz-Romero et al. 2026, Sec. 3.4): Gaussian noise of sigma quantization
    steps on the measured x and phi, then rounding to the quantization step. Steps from
    Calculations.m: qPos = 0.054/16000 m, qAng = 2*pi/65535 rad. Default sigma = 0.5.
  * a generic controller: ctrl(z, r) -> a [m/s^2], called every nMPC-th Control-Routine call
    (10 ms) and held in between, exactly like the MPC block. z = clamped observer state.

Optionally a teacher (V1+) is evaluated on the SAME z at every controller call (DAgger labels).
Drop rule = course mode logic: |phi| > 20 deg or |x| >= 0.15 m.
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'analysis'))
import lnsim  # noqa: E402

Q_POS = 0.054 / 16000
Q_ANG = 2 * np.pi / 65535
V_CLAMP = 0.5
XI_GAIN = 6.68          # xi = phid + 6.68 phi (rad/s), recoverable if |xi| < 1.9 and |xdot| < 0.2


TEACHER = 'M3'   # 7 Dec 2026: M3 is the main MPC and the NN teacher (Lab_Plan_Dec2026 6.1)


def make_v1plus():
    """Teacher MPC (function name kept so the pipeline is unchanged).
    M3 = V1+ without the speed limit: qD [2000 0 1000], Np 20, Nc 5 (blocking [1 1 1 1 16]),
    Ts 10 ms, a +-10 hard, x +-0.15 soft, no xdot limit (vLim = Inf; lnsim skips the constraint).
    M2 = V1+ (xdot +-0.5 soft), the teacher of the 30 Nov run. vClamp +-0.5 on the observer speed
    stays in front of the controller for both (as on the rig)."""
    vlim = np.inf if TEACHER == 'M3' else 0.5
    return lnsim.MPC([2000, 0, 1000], Ts=0.01, Np=20, xLim=0.15, vLim=vlim)


FAILS = [0]


def v1plus_ctrl(mpc):
    """lnsim.MPC.move returns 0.0 when osqp stops without a solution (seen in 6 of ~379k
    calls, all after a long warm-started sequence; step A, 30 Nov). Retry once from a cold
    start before accepting the fallback; FAILS counts the cases that still fail."""
    def f(z, r):
        z = np.asarray(z, float)
        a, it = mpc.move(z, r)
        if it < 0:
            mpc.prob.warm_start(x=np.zeros(mpc.nz), y=np.zeros(mpc.Ac.shape[0]))
            a, it = mpc.move(z, r)
            if it < 0:
                FAILS[0] += 1
        return a
    return f


def simulate(ctrl, x0, T=3.0, r_of_t=lambda t: 0.0, teacher=None, sigma=0.5, seed=0,
             fISR=500, nMPC=5, dt=1 / 4000, events=()):
    m, g, l, fr, A, B = lnsim.m, lnsim.g, lnsim.l, lnsim.fr, lnsim.A, lnsim.B
    Ip = m * l**2 / 3; Jp = Ip + m * l**2
    rng = np.random.default_rng(seed)
    x, xd, ph, phd = map(float, x0)
    vset = 0.0; iI = 0.0; cnt = 0; aHold = 0.0
    nsub = int(round(1 / (fISR * dt))); N = int(round(T / dt)); Tisr = 1 / fISR
    from scipy.signal import place_poles
    Cm = np.array([[1, 0, 0, 0], [0, 0, 1, 0]], float)
    Lo = place_poles(A.T, Cm.T, [-200, -205, -210, -215]).gain_matrix.T
    xh = np.array([x, xd, ph, phd]); vm = xd; im = 0.0
    ev = sorted(events); evi = 0
    samp = {k: [] for k in ('t', 'z0', 'z1', 'z2', 'z3', 'r', 'a', 'a_teacher')}
    traj = {k: [] for k in ('t', 'x', 'xd', 'phi', 'phid')}
    dropped = None
    for n in range(N):
        t = n * dt
        while evi < len(ev) and t >= ev[evi][0]:
            phd += ev[evi][1]; evi += 1
        if n % nsub == 0:
            # course observer: internal drive model + Luenberger on measured (x, phi)
            vr = max(-0.5, min(0.5, vset)); em = vr - vm
            am = max(-10, min(10, 100 * em + 30 * im)); im += em * Tisr; vm += am * Tisr
            if sigma is None:
                y = np.array([x, ph])
            else:
                y = np.array([np.round((x + sigma * Q_POS * rng.standard_normal()) / Q_POS) * Q_POS,
                              np.round((ph + sigma * Q_ANG * rng.standard_normal()) / Q_ANG) * Q_ANG])
            xh = xh + Tisr * (A @ xh + B.ravel() * am + Lo @ (y - Cm @ xh))
            z = xh.copy(); z[1] = max(-V_CLAMP, min(V_CLAMP, z[1]))       # vClamp
            r = r_of_t(t)
            if cnt == 0:
                aHold = float(ctrl(z, r))
                at = float(teacher(z, r)) if teacher is not None else np.nan
                for k, v in zip(samp, (t, z[0], z[1], z[2], z[3], r, aHold, at)):
                    samp[k].append(v)
                traj['t'].append(t); traj['x'].append(x); traj['xd'].append(xd)
                traj['phi'].append(ph); traj['phid'].append(phd)
            cnt = (cnt + 1) % nMPC
            vset += aHold / fISR
        vref = max(-0.5, min(0.5, vset)); e = vref - xd
        u = 100.0 * e + 30 * iI
        acart = max(-10.0, min(10.0, u))
        if acart == u:
            iI += e * dt
        phdd = (m * g * l * np.sin(ph) + m * l * acart * np.cos(ph) - Ip * fr * phd) / Jp
        xd += acart * dt; x += xd * dt
        phd += phdd * dt; ph += phd * dt
        if abs(ph) > np.deg2rad(20) or abs(x) >= 0.15:
            dropped = t
            break
    out = {k: np.array(v) for k, v in samp.items()}
    out['traj'] = {k: np.array(v) for k, v in traj.items()}
    out['dropped'] = dropped
    return out


def catch_state(rng, xi_max=1.9, xd_max=0.2):
    """Random catch state inside the course catch window (|phi| < 15 deg, |phid| < 130 deg/s,
    |x| < 30 mm) with |xi| < xi_max and |xdot| < xd_max (recoverable rule for 1.9 / 0.2)."""
    while True:
        ph = np.deg2rad(rng.uniform(-15, 15))
        phd = np.deg2rad(rng.uniform(-130, 130))
        if abs(phd + XI_GAIN * ph) < xi_max:
            return np.array([rng.uniform(-0.03, 0.03), rng.uniform(-xd_max, xd_max), ph, phd])


def step_ref(r0, r1, t_step):
    return lambda t: r0 if t < t_step else r1


class NumpyNet:
    """Forward pass of the trained network (weights from export), used inside the simulator."""
    def __init__(self, npz):
        d = np.load(npz)
        self.W = [d[f'W{i}'] for i in range(3)]; self.b = [d[f'b{i}'] for i in range(3)]
        self.mu, self.sd, self.amax = d['mu'], d['sd'], float(d['amax'])

    def __call__(self, z, r):
        h = (features(z, r) - self.mu) / self.sd
        h = np.maximum(self.W[0] @ h + self.b[0], 0)
        h = np.maximum(self.W[1] @ h + self.b[1], 0)
        return float(self.amax * np.tanh(self.W[2] @ h + self.b[2])[0])


def features(z, r):
    """Network inputs: x, x - r, xdot (clamped), phi, phidot. No previous output (copycat,
    Diaz-Romero 2026 Sec. 4.5); V1+ has MVRate = 0, so its move does not depend on it."""
    return np.array([z[0], z[0] - r, z[1], z[2], z[3]], float)
