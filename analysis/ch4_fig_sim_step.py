"""Figure for section 4.6.1: simulated step from 0 to 100 mm with L1, L2, M2 and M3 (nominal case).
Nonlinear simulation of the repo (nn/common.py) with observer and speed clamp, no sensor noise."""
import numpy as np

import ch4_style as s
import common as c
import lnsim

# ---- settings ----
STEP, T_STEP, T_END, BAND = 0.10, 0.2, 2.2, 0.020      # [m], [s], [s], [m]
# ------------------


def lqr(q):
    K = lnsim.lqr_c(q)
    return lambda z, r: float(-K @ (np.asarray(z) - np.array([r, 0, 0, 0])))


def mpc(vlim):
    return c.v1plus_ctrl(lnsim.MPC([2000, 0, 1000], Np=20, xLim=0.15, vLim=vlim))


ctrl = {'L1': (lqr([1000, 0, 1000]), 1), 'L2': (lqr([2000, 0, 1000]), 1),   # LQR every 2 ms
        'M2': (mpc(0.5), 5), 'M3': (mpc(np.inf), 5)}                        # MPC every 10 ms
out = {}
for n, (f, hold) in ctrl.items():
    o = c.simulate(f, [0, 0, 0, 0], T=T_END + T_STEP, r_of_t=c.step_ref(0, STEP, T_STEP), sigma=None, nMPC=hold)
    t, x = o['traj']['t'] - T_STEP, o['traj']['x']
    last = np.where(np.abs(x - STEP) > BAND)[0][-1]
    out[n] = (t, x, o['traj']['phi'], o['a'], o['t'] - T_STEP)
    e = np.abs(x - STEP); i = last                                 # interpolate the entry into the band
    ts = t[i] + (t[i+1] - t[i])*(e[i] - BAND)/(e[i] - e[i+1])
    print(f'{n}: band of +-{1000*BAND:.0f} mm reached after {ts:.2f} s, peak {1000*x.max():.1f} mm, '
          f'largest |a| {np.abs(o["a"]).max():.2f} m/s^2')
same = max(np.abs(out['M2'][1] - out['M3'][1]).max()*1000, np.abs(out['M2'][3] - out['M3'][3]).max())
print(f'largest difference M2 - M3 (mm or m/s^2): {same:.4f}')

fig, ax = s.figure(11, 3, 1, sharex=True)
for a in (ax[0],):
    for y in (STEP - BAND, STEP + BAND):
        a.axhline(1000*y, color=(0.2, 0.2, 0.2), lw=1, ls=':')
lines = [('L1', 'L1', s.GREY, '-'), ('L2', 'L2', s.RED, '--')]
lines += [('M3', 'M2 and M3 (identical)', s.BLUE, '-')] if same < 0.05 else \
         [('M2', 'M2', s.BLUE, ':'), ('M3', 'M3', s.BLUE, '-')]
for n, lab, col, ls in lines:
    t, x, ph, a, ta = out[n]
    ax[0].plot(t, 1000*x, color=col, ls=ls, label=lab)
    ax[1].plot(t, np.rad2deg(ph), color=col, ls=ls)
    ax[2].step(ta, a, where='post', color=col, ls=ls)
for a, lab in zip(ax, ('position [mm]', r'angle $\varphi$ [°]', r'command $a$ [m/s$^2$]')):
    a.set_ylabel(lab)
ax[2].set_xlabel('time after the set-point step [s]'); ax[2].set_xlim(-0.1, 2.0)
fig.align_ylabels(ax)
fig.legend(loc='outside upper center', ncols=4)
s.save(fig, 'ch4_sim_step.pdf')
