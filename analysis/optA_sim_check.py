"""Option A check: does a longer horizon (Np 30, blocking) make the track constraint useful
without losing V1+'s catch robustness?  Uses the lnsim.py plant/MPC; adds (1) the observer speed
clamp for BOTH controllers (fairness rule) and (2) a 100 ms input pulse on the acceleration
command (the planned lab disturbance).

Written 24 Nov 2026. Added to the repo 29 Dec 2026 with one more controller case, "M3: no x limit".
Run from the repo root, for example:
  python analysis/optA_sim_check.py catch "V1+ MPC Np20" "M3: V1+ no speed limit"
"""
import sys, json, time, os
import numpy as np
from scipy.signal import place_poles
from lnsim import A, B, m, g, l, fr, MPC, lqr_c

Cm = np.array([[1, 0, 0, 0], [0, 0, 1, 0]], float)
LO = place_poles(A.T, Cm.T, [-200, -205, -210, -215]).gain_matrix.T


def simulate(ctrl, x0, T=3.0, r0=0.0, r_steps=(), fISR=500, nMPC=5, dt=1 / 4000,
             delay_steps=0, l_scale=1.0, d_amax=10.0, d_lag=0.0, pulse=None, clamp=(os.environ.get('CLAMP','1')=='1'),
             vset0=0.0, drop_x=0.15):
    lp = l * l_scale; Ip = m * lp**2 / 3; Jp = Ip + m * lp**2
    x, xd, ph, phd = map(float, x0)
    vset = vset0; iI = 0.0; cnt = 0; aHold = 0.0; Tisr = 1 / fISR
    nsub = int(round(1 / (fISR * dt))); N = int(round(T / dt))
    xh = np.array([x, xd, ph, phd]); vm = xd; im = 0.0
    hist = []; alag = 0.0
    peak_x = abs(x); t_drop = None; sat_n = 0; isr_n = 0; it_max = 0
    xs = []
    for n in range(N):
        t = n * dt
        if n % nsub == 0:
            r = r0
            for (ts, rv) in r_steps:
                if t >= ts:
                    r = rv
            vd = pulse[1] if (pulse is not None and pulse[3] == 'v' and pulse[0] <= t < pulse[0] + pulse[2]) else 0.0
            vr = max(-0.5, min(0.5, vset + vd)); em = vr - vm
            am = max(-10, min(10, 100 * em + 30 * im)); im += em * Tisr; vm += am * Tisr
            phm = ph
            if pulse is not None and pulse[3] == 'phi' and pulse[0] <= t < pulse[0] + pulse[2]:
                phm = ph + pulse[1]
            y = np.array([x, phm])
            xh = xh + Tisr * (A @ xh + B.ravel() * am + LO @ (y - Cm @ xh))
            meas = xh.copy()
            if clamp:
                meas[1] = max(-0.5, min(0.5, meas[1]))
            hist.append(meas)
            xm = hist[max(0, len(hist) - 1 - delay_steps)]
            if ctrl[0] == 'lqr':
                a_cmd = -ctrl[1][0] * (xm[0] - r) - ctrl[1][1:] @ xm[1:]
                if len(ctrl) > 2:
                    a_cmd = max(-ctrl[2], min(ctrl[2], a_cmd))
            else:
                if cnt == 0:
                    aHold, it = ctrl[1].move(xm, r)
                    it_max = max(it_max, it)
                cnt = (cnt + 1) % nMPC
                a_cmd = aHold
            if pulse is not None and pulse[3] == 'a':
                t0, amp, dur, _ = pulse
                if t0 <= t < t0 + dur:
                    a_cmd = a_cmd + amp
            vset += a_cmd / fISR
            isr_n += 1
            if abs(vset) > 0.5:
                sat_n += 1
            xs.append((t, x))
        vd2 = pulse[1] if (pulse is not None and pulse[3] == 'v' and pulse[0] <= t < pulse[0] + pulse[2]) else 0.0
        if pulse is not None and pulse[3] == 'push' and pulse[0] <= t < pulse[0] + dt:
            phd += pulse[1]
        vref = max(-0.5, min(0.5, vset + vd2)); e = vref - xd
        u = 100 * e + 30 * iI
        ac0 = max(-d_amax, min(d_amax, u))
        if ac0 == u:
            iI += e * dt
        if d_lag > 0:
            alag += (ac0 - alag) * dt / d_lag; acart = alag
        else:
            acart = ac0
        phdd = (m * g * lp * np.sin(ph) + m * lp * acart * np.cos(ph) - Ip * fr * phd) / Jp
        xd += acart * dt; x += xd * dt; phd += phdd * dt; ph += phd * dt
        peak_x = max(peak_x, abs(x))
        if abs(ph) > np.deg2rad(20) or abs(x) >= drop_x:
            t_drop = t
            break
    xs = np.array(xs)
    return dict(drop=t_drop is not None, peak_x=peak_x, sat=sat_n / max(isr_n, 1), xs=xs)


W = 6.68
import os
PULSE_KIND=os.environ.get('PK','a'); PULSE_DUR=float(os.environ.get('PD','0.1'))
PULSE_AMPS=[float(v) for v in os.environ.get('PA','2,4,6,8,10').split(',')]
CASES = {
    'nominal': {},
    'drive lag 10 ms': {'d_lag': 0.01},
    'sensor delay 6 ms': {'delay_steps': 3},
    'drive amax 6': {'d_amax': 6.0},
    'l +20%': {'l_scale': 1.2},
}


def catch_states():
    out = []
    for phd_deg in (5, 10, 14):
        ph = np.deg2rad(phd_deg)
        for xi in (-0.5, -1.0, -1.4, -1.8):
            for v in (0.0, 0.25, -0.25):
                for s in (1, -1):
                    out.append(np.array([0.0, s * v, s * ph, s * (xi - W * ph)]))
    return out


def ctrl_factory(name):
    if name == 'L1 course LQR':
        return ('lqr', lqr_c([1000, 0, 1000]))
    if name == 'L2 LQR q2000':
        return ('lqr', lqr_c([2000, 0, 1000]))
    if name == 'V1+ MPC Np20':
        return ('mpc', MPC([2000, 0, 1000], Np=20, xLim=0.15, vLim=0.5))
    if name == 'A: MPC Np30 x0.13':
        return ('mpc', MPC([2000, 0, 1000], Np=30, moves=[1, 1, 1, 2, 3, 4, 8, 10], xLim=0.13, vLim=0.5))
    if name == 'A: MPC Np30 x0.15':
        return ('mpc', MPC([2000, 0, 1000], Np=30, moves=[1, 1, 1, 2, 3, 4, 8, 10], xLim=0.15, vLim=0.5))
    if name == 'A: MPC Np40 x0.13':
        return ('mpc', MPC([2000, 0, 1000], Np=40, moves=[1, 1, 1, 2, 3, 4, 8, 20], xLim=0.13, vLim=0.5))
    if name == 'A-ablation: Np30 no x limit':
        return ('mpc', MPC([2000, 0, 1000], Np=30, moves=[1, 1, 1, 2, 3, 4, 8, 10], xLim=np.inf, vLim=0.5))
    if name == 'L2s LQR q2000 clipped 10':
        return ('lqr', lqr_c([2000, 0, 1000]), 10.0)
    if name == 'L1s course LQR clipped 10':
        return ('lqr', lqr_c([1000, 0, 1000]), 10.0)
    if name == 'M3: V1+ no speed limit':
        return ('mpc', MPC([2000, 0, 1000], Np=20, xLim=0.15, vLim=np.inf))
    if name == 'M3: no x limit':   # added 29 Dec: only the acceleration limit remains
        return ('mpc', MPC([2000, 0, 1000], Np=20, xLim=np.inf, vLim=np.inf))
    if name == 'M1: MPC q1000 Np20':
        return ('mpc', MPC([1000, 0, 1000], Np=20, xLim=0.15, vLim=0.5))
    raise KeyError(name)


def run(which):
    res = {}
    names = sys.argv[2:]
    for name in names:
        t0 = time.time(); r = {}
        if which == 'catch':
            for cname, kw in CASES.items():
                held = 0
                for s in catch_states():
                    o = simulate(ctrl_factory(name), s, T=3.0, **kw)
                    held += (not o['drop'])
                r[cname] = held
            r['total'] = sum(r.values())
        elif which == 'pulse2':
            kind = PULSE_KIND; dur = PULSE_DUR; amps = PULSE_AMPS
            for where, xpark in (('centre', 0.0), ('x100', 0.10)):
                row = {}
                for amp in amps:
                    o = simulate(ctrl_factory(name), [xpark, 0, 0, 0], T=4.0, r0=xpark, pulse=(0.2, amp, dur, kind))
                    row[amp] = ('drop' if o['drop'] else 'held', round(1000 * o['peak_x'], 1))
                r[where] = row
        elif which == 'pulse':
            # D: cart parked at Set_Pos 100 mm, pulse toward the end (+); C: at centre
            for where, xpark in (('centre', 0.0), ('x100', 0.10)):
                row = {}
                for amp in (2, 3, 4, 5, 6, 7, 8, 10):
                    o = simulate(ctrl_factory(name), [xpark, 0, 0, 0], T=3.0, r0=xpark, pulse=(0.2, amp, 0.1, 'a'))
                    row[amp] = ('drop' if o['drop'] else 'held', round(1000 * o['peak_x'], 1))
                r[where] = row
        elif which == 'step':
            for (a0, a1) in ((0.0, 0.10), (-0.10, 0.10)):
                o = simulate(ctrl_factory(name), [a0, 0, 0, 0], T=4.0, r0=a0, r_steps=((0.2, a1),))
                xs = o['xs']; err = np.abs(xs[:, 1] - a1)
                bad = np.where(err > 0.02)[0]
                ts = (xs[bad[-1] + 1, 0] - 0.2) if len(bad) and bad[-1] < len(xs) - 1 else (0.0 if not len(bad) else np.nan)
                over = 1000 * max(0.0, (np.max(xs[:, 1]) - a1) if a1 > a0 else 0)
                r[f'{a0:+.2f}->{a1:+.2f}'] = dict(drop=o['drop'], ts20=round(float(ts), 3),
                                                  peak_mm=round(1000 * o['peak_x'], 1), over_mm=round(over, 1))
        r['sec'] = round(time.time() - t0, 1)
        res[name] = r
        print(name, json.dumps(r), flush=True)
    return res


if __name__ == '__main__':
    run(sys.argv[1])
