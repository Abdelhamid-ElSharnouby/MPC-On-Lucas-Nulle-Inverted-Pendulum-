"""Figure for section 4.2.4: handover window of the course logic and the limit of recoverable states.
Pure calculation from the linear model, no simulation and no recordings."""
import numpy as np

import ch4_style as s

# ---- settings (Table 4.1 and 4.2) ----
A_MAX, V_MAX = 10.0, 0.5            # drive limits [m/s^2], [m/s]
PHI_WIN, PHID_WIN = 15.0, 130.0     # handover window [deg], [deg/s]
m, l, g = 0.3, 0.165, 9.81
# --------------------------------------

J = m*l**2/3 + m*l**2
w, b = np.sqrt(m*g*l/J), m*l/J
xi_max = b*A_MAX/w*(1 - np.exp(-w*V_MAX/A_MAX))                  # Eq. (4.8), rad/s
print(f'omega = {w:.3f} 1/s, b = {b:.3f} 1/m, xi limit = {xi_max:.3f} rad/s = {np.rad2deg(xi_max):.1f} deg/s')

phi = np.linspace(-20, 20, 401)
hi, lo = np.rad2deg(xi_max) - w*phi, -np.rad2deg(xi_max) - w*phi  # phi in deg -> phidot in deg/s
gp, gd = np.meshgrid(np.linspace(-PHI_WIN, PHI_WIN, 1501), np.linspace(-PHID_WIN, PHID_WIN, 1501))
share = np.mean(np.abs(gd + w*gp) <= np.rad2deg(xi_max))
print(f'share of the window inside the limit: {100*share:.0f} %')

fig, ax = s.figure(8.5)
ax.fill_between(phi, lo, hi, color=s.PALE, lw=0, zorder=0.5)
ax.plot(phi, hi, color=s.BLUE); ax.plot(phi, lo, color=s.BLUE)
ax.plot(phi, -w*phi, color=s.GREY, lw=0.9, ls='--')
P, D = PHI_WIN, PHID_WIN
ax.plot([-P, P, P, -P, -P], [-D, -D, D, D, -D], color=s.RED, lw=1.4)
ax.text(9.2, 85, 'cannot be\nrecovered', ha='center', va='center')
ax.text(-9.2, -85, 'cannot be\nrecovered', ha='center', va='center')
ax.text(4.0, 38, 'recoverable (best case)', ha='center', va='center')
ax.text(14.6, 137, 'handover window', ha='right', va='bottom', color=s.RED)
ax.annotate(r'$\xi = +1.93$ rad/s', xy=(-5.2, np.rad2deg(xi_max) + 5.2*w), xytext=(-3.3, 165),
            ha='left', va='center', color=s.BLUE, arrowprops=dict(arrowstyle='-', color=s.BLUE, lw=0.7))
ax.text(17.2, -w*17.2 + 12, r'$\xi = 0$', color=s.GREY, ha='left', va='bottom')
ax.set(xlim=(-20, 20), ylim=(-185, 185), xticks=range(-20, 21, 5), yticks=range(-180, 181, 60),
       xlabel=r'angle $\varphi$ [°]', ylabel=r'angular velocity $\dot\varphi$ [°/s]')
s.save(fig, 'ch4_xi_limit.pdf')
