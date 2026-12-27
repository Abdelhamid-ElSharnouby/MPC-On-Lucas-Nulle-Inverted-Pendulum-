"""Figure for section 4.2: model of the cart and pendulum.
All positions are in centimetres on the page. Redrawn after the drawing in the Lucas-Nuelle course SO2802-3H,
with the symbols of the thesis: input a, angle phi from upright, positive to the left."""
import numpy as np
from matplotlib.patches import Arc, Circle, Polygon, Rectangle

import ch4_style as s

# ---- settings ----
W, H = 9.0, 6.4                       # figure size in cm
TILT = 24                             # drawn angle of the pendulum in degrees, positive to the left
ROD = 3.6                             # drawn length of the pendulum
COG = 2.0                             # drawn distance from pivot to centre of gravity
PIVOT = np.array([5.0, 1.95])
ORIGIN = 1.6                          # drawn position of x = 0
GROUND = 0.95
# ------------------

p = np.radians(TILT)
along = np.array([-np.sin(p), np.cos(p)])         # from the pivot to the tip
side = np.array([np.cos(p), np.sin(p)])           # across the pendulum, to the right
cog = PIVOT + COG*along
black = 'black'

fig = s.plt.figure(figsize=(W/2.54, H/2.54))
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W); ax.set_ylim(0, H); ax.set_aspect('equal'); ax.axis('off')


def arrow(start, end, color=black, style='-|>', lw=1.1):
    ax.annotate('', xy=end, xytext=start, zorder=6,
                arrowprops=dict(arrowstyle=style, color=color, lw=lw, shrinkA=0, shrinkB=0, mutation_scale=9))


def label(x, y, text, color=black, **kw):
    ax.text(x, y, text, color=color, ha='center', va='center', fontsize=11, zorder=7, **kw)


# axis, cart, pendulum
ax.plot([0.5, 8.5], [GROUND, GROUND], color=black, lw=1.2)
ax.add_patch(Rectangle((PIVOT[0] - 1.1, GROUND), 2.2, PIVOT[1] - GROUND, fc=s.PALE, ec=black, lw=1.0, zorder=2))
b = 0.10                              # half the width of the pendulum
rod = [PIVOT - b*side, PIVOT + b*side, PIVOT + ROD*along + b*side, PIVOT + ROD*along - b*side]
ax.add_patch(Polygon(rod, fc=s.BLUE, ec=black, lw=0.8, zorder=3))
ax.add_patch(Circle(PIVOT, 0.17, fc='white', ec=black, lw=1.0, zorder=4))
ax.add_patch(Circle(cog, 0.09, fc='white', ec=black, lw=0.9, zorder=5))

# angle phi, from upright to the pendulum
ax.plot([PIVOT[0]]*2, [PIVOT[1] + 0.17, PIVOT[1] + 3.9], color=s.GREY, lw=0.9, ls=(0, (5, 3)), zorder=1)
r = 3.0
ax.add_patch(Arc(PIVOT, 2*r, 2*r, theta1=90, theta2=90 + TILT - 5, color=black, lw=1.1, zorder=5))
end = np.radians(90 + TILT - 5.5)
tip = PIVOT + r*along + b*side
arrow(PIVOT + r*np.array([np.cos(end), np.sin(end)]), tip)
mid = np.radians(90 + TILT/2)
label(*(PIVOT + (r + 0.28)*np.array([np.cos(mid), np.sin(mid)])), r'$\varphi$')

# distance l from the pivot to the centre of gravity
off = 1.15*side
for q in (PIVOT, cog):
    ax.plot(*zip(q + 0.22*side, q + off + 0.12*side), color=s.GREY, lw=0.7, zorder=1)
arrow(PIVOT + off, cog + off, style='<|-|>', lw=0.9)
label(*((PIVOT + cog)/2 + off + 0.25*side), '$l$')

# weight, mass, position, acceleration
arrow(cog, cog - [0, 1.25], color=s.RED)
label(cog[0] - 0.35, cog[1] - 0.95, '$mg$', color=s.RED)
label(*(PIVOT + 2.75*along - 0.45*side), '$m$')
ax.plot([ORIGIN]*2, [0.25, GROUND + 0.15], color=black, lw=0.9)
ax.plot([PIVOT[0]]*2, [0.25, GROUND], color=black, lw=0.9)
arrow((ORIGIN, 0.42), (PIVOT[0], 0.42))
label((ORIGIN + PIVOT[0])/2, 0.64, '$x$')
label(ORIGIN, GROUND + 0.36, '$0$')
arrow((6.1, 1.45), (7.5, 1.45), lw=1.4)
label(6.85, 1.72, '$a$')

s.save(fig, 'ch4_model.pdf')
