"""Implementation check, step 2: does the MPC update rate (10 ms, held) explain M2's worse hold at 0 -> 100?

Why: step 1 (check_mpc_command.py) showed the MPC on the F28335 computes the LQR-equivalent command
from the same state, so the gap to L2 is not a computation error. What differs when the MPC DRIVES
the cart is (a) it updates every 10 ms (solved every 5th 2 ms Control-Routine call, zero-order hold
in between) while the LQR updates every 2 ms, (b) the soft x / xdot limits may shape the approach,
(c) its gain is a few % higher.

Setup (campaign-1): nonlinear pendulum, drive speed loop (0.5 m/s, PI 100/30, 10 m/s^2), course
v_set integrator, course observer, observer speed clamp +-0.5 for BOTH controllers, 500 Hz routine,
step Set_Pos 0 -> 100 mm at t = 0.2 s. Variants isolate one factor each:
    L2 every 2 ms (as built) | L2 held 10 ms | V1+ every 10 ms (as built) | V1+ every 2 ms |
    V1+ without soft limits, every 10 ms.
Plant cases: nominal; drive lag 10 ms + sensor delay 6 ms.
v_gain (observer speed over-read factor) exists for what-if runs but a CONSTANT over-read is not a
faithful model of the rig (there the over-read appears when the drive saturates); with v_gain=2.5 every
controller oscillates far more than on the rig, so it is not used for conclusions.

Metrics as on the rig: time from the step until x stays within 80-120 mm, hold mean / std /
peak-to-peak for t >= 2 s after the step, peak x, peak |a|, fraction of MPC solves where a
constraint changed the command (|u - u_unconstrained| > 0.01 m/s^2).
Run from the repo root:  python analysis/sim_update_rate_check.py
"""
import numpy as np
from scipy.signal import place_poles
from lnsim import A, B, m, g, l, fr, MPC, lqr_c

CM = np.array([[1, 0, 0, 0], [0, 0, 1, 0]], float)
LO = place_poles(A.T, CM.T, [-200, -205, -210, -215]).gain_matrix.T


class HeldLQR:
    """LQR evaluated like the MPC (every nMPC-th call, held) - isolates the hold effect."""
    def __init__(self, K):
        self.K = K

    def move(self, x0, r):
        e = x0 - np.array([r, 0, 0, 0])
        return float(-self.K @ e), 0


def simulate(ctrl, kind, nupd, T=5.2, t_step=0.2, r1=0.10, fISR=500, dt=1 / 4000,
             delay_steps=0, d_lag=0.0, v_gain=1.0):
    x = xd = ph = phd = 0.0
    vset = 0.0; iI = 0.0; cnt = 0; aHold = 0.0; Tisr = 1 / fISR
    nsub = int(round(1 / (fISR * dt))); N = int(round(T / dt))
    xh = np.zeros(4); vm = 0.0; im = 0.0; hist = []; alag = 0.0
    log_t, log_x, log_a = [], [], []
    n_solve = n_active = 0
    Kunc = ctrl.gain() if hasattr(ctrl, 'gain') else None
    for n in range(N):
        t = n * dt
        if n % nsub == 0:
            r = r1 if t >= t_step else 0.0
            # course observer with its internal drive model
            vr = max(-0.5, min(0.5, vset)); em = vr - vm
            am = max(-10, min(10, 100 * em + 30 * im)); im += em * Tisr; vm += am * Tisr
            xh = xh + Tisr * (A @ xh + B.ravel() * am + LO @ (np.array([x, ph]) - CM @ xh))
            meas = xh.copy(); meas[1] *= v_gain                         # rig: observer over-reads speed 2-3x
            meas[1] = max(-0.5, min(0.5, meas[1]))                    # vClamp, both controllers
            hist.append(meas)
            xm = hist[max(0, len(hist) - 1 - delay_steps)]
            if kind == 'lqr':
                a_cmd = float(-ctrl[0] * (xm[0] - r) - ctrl[1:] @ xm[1:])
            else:
                if cnt == 0:
                    aHold, _ = ctrl.move(xm, r)
                    if Kunc is not None:
                        n_solve += 1
                        u_unc = float(-Kunc @ (xm - np.array([r, 0, 0, 0])))
                        n_active += abs(aHold - u_unc) > 0.01
                cnt = (cnt + 1) % nupd
                a_cmd = aHold
            vset += a_cmd / fISR
            log_t.append(t); log_x.append(x); log_a.append(a_cmd)
        vref = max(-0.5, min(0.5, vset)); e = vref - xd
        u = 100 * e + 30 * iI; ac0 = max(-10, min(10, u))
        if ac0 == u:
            iI += e * dt
        if d_lag > 0:
            alag += (ac0 - alag) * dt / d_lag; acart = alag
        else:
            acart = ac0
        J = m * l**2 / 3 + m * l**2
        phdd = (m * g * l * np.sin(ph) + m * l * acart * np.cos(ph) - (m * l**2 / 3) * fr * phd) / J
        xd += acart * dt; x += xd * dt; phd += phdd * dt; ph += phd * dt
        if abs(ph) > np.deg2rad(20) or abs(x) >= 0.15:
            return dict(drop=t)
    t = np.array(log_t) - t_step; xs = 1000 * np.array(log_x); a = np.array(log_a)
    post = t >= 0
    inside = np.abs(xs - 1000 * r1) <= 20
    bad = np.where(post & ~inside)[0]
    t_in = t[bad[-1] + 1] if len(bad) and bad[-1] + 1 < len(t) else (0.0 if not len(bad) else np.nan)
    hold = xs[t >= 2.0]
    return dict(drop=None, t_in=t_in, mean=hold.mean(), std=hold.std(), p2p=np.ptp(hold),
                peak=xs[post].max(), amax=np.abs(a[post]).max(),
                active=(n_active / n_solve) if n_solve else np.nan)


def variants():
    K2 = lqr_c([2000, 0, 1000])
    return [
        ('L2 every 2 ms (as built)', 'lqr', K2, 1),
        ('L2 held 10 ms', 'mpc', HeldLQR(K2), 5),
        ('V1+ MPC every 10 ms (as built)', 'mpc', MPC([2000, 0, 1000], xLim=0.15, vLim=0.5), 5),
        ('V1+ MPC every 2 ms', 'mpc', MPC([2000, 0, 1000], xLim=0.15, vLim=0.5), 1),
        ('V1+ MPC no soft limits, 10 ms', 'mpc', MPC([2000, 0, 1000], xLim=np.inf, vLim=np.inf), 5),
    ]


def main():
    cases = [('nominal', {}), ('drive lag 10 ms + sensor delay 6 ms', dict(d_lag=0.01, delay_steps=3))]
    for cname, kw in cases:
        print(f'\n=== {cname} ===')
        print(f'{"variant":34s} {"in 80-120 from":>14s} {"hold mean":>9s} {"std":>6s} {"p2p":>6s} {"peak":>6s} {"max|a|":>7s} {"constr. active":>14s}')
        for name, kind, ctrl, nupd in variants():
            o = simulate(ctrl, kind, nupd, **kw)
            if o['drop'] is not None:
                print(f'{name:34s} DROP at {o["drop"]:.2f} s'); continue
            act = '' if np.isnan(o['active']) else f'{100 * o["active"]:.0f} % of solves'
            print(f'{name:34s} {o["t_in"]:12.2f} s {o["mean"]:8.1f}  {o["std"]:5.1f}  {o["p2p"]:5.1f}  {o["peak"]:5.0f}  {o["amax"]:6.2f}  {act:>14s}')


if __name__ == '__main__':
    main()
