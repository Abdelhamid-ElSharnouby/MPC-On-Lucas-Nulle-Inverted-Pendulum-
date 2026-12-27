"""Figure for section 4.5.3: M3 with and without the terminal cost P.
Nonlinear simulation of the repo (nn/common.py), no sensor noise, pendulum released at a small angle."""
import numpy as np
from unittest import mock

import ch4_style as s
import common as c
import lnsim

# ---- settings ----
PHI0_DEG, T_END = 1.0, 3.0
# ------------------


def m3(terminal):
    if terminal:
        return lnsim.MPC([2000, 0, 1000], Np=20, xLim=0.15, vLim=np.inf)
    # without terminal cost: the last step gets the ordinary stage weight Q instead of P
    with mock.patch.object(lnsim.sla, 'solve_discrete_are', lambda Ad, Bd, Q, R: Q):
        return lnsim.MPC([2000, 0, 1000], Np=20, xLim=0.15, vLim=np.inf)


runs = {}
for name, term in (('with terminal cost', True), ('without terminal cost', False)):
    mpc = m3(term)
    z = np.max(np.abs(np.linalg.eigvals(mpc.Ad - mpc.Bd @ mpc.gain()[None])))
    o = c.simulate(c.v1plus_ctrl(mpc), [0, 0, np.deg2rad(PHI0_DEG), 0], T=T_END, sigma=None)
    runs[name] = o
    print(f'{name}: largest eigenvalue {z:.3f}, dropped: {o["dropped"]}')

fig, ax = s.figure(8.5, 2, 1, sharex=True)
for (name, o), col, ls in zip(runs.items(), (s.BLUE, s.RED), ('-', '--')):
    t = o['traj']['t']
    ax[0].plot(t, 1000*o['traj']['x'], color=col, ls=ls, label=name)
    ax[1].plot(t, np.rad2deg(o['traj']['phi']), color=col, ls=ls)
    if o['dropped'] is not None:
        for a in ax:
            a.axvline(o['dropped'], color=s.GREY, lw=0.9, ls='--')
        ax[0].text(o['dropped'] + 0.04, 0.06, 'dropped', color=s.GREY, transform=ax[0].get_xaxis_transform())
ax[0].set_ylabel('position [mm]'); ax[1].set_ylabel(r'angle $\varphi$ [°]')
ax[1].set_xlabel('time [s]'); ax[1].set_xlim(0, T_END)
fig.align_ylabels(ax)
fig.legend(loc='outside upper center', ncols=2)
s.save(fig, 'ch4_terminal_cost.pdf')
