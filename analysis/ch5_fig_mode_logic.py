"""Figure for the model section of Chapter 5: which controller drives the cart, and when it changes.
Read from the wiring of "Controller Selection 1" and "Controller Selection 2" (.slx fd4f8d6). No data.
Put this file into <MPC repo>/analysis/ (next to ch4_style.py) and run it there."""
from matplotlib.patches import FancyArrowPatch, Rectangle

import ch4_style as s

OUT = 'ch5_mode_logic.pdf'

fig, ax = s.figure(7.0)
ax.set(xlim=(0, 14), ylim=(0, 7)); ax.axis('off')


def box(x, y, w, h, head, body, focus=False):
    ax.add_patch(Rectangle((x, y), w, h, fc=s.PALE if focus else 'white', ec=s.BLUE if focus else s.GREY, lw=1.4))
    ax.text(x + w/2, y + h - 0.38, head, ha='center', va='center', color=s.BLUE if focus else 'black')
    ax.text(x + w/2, y + (h - 0.55)/2, body, ha='center', va='center')


def arrow(a, b, color='black'):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle='-|>', mutation_scale=11, lw=1.2, color=color, shrinkA=0, shrinkB=0))


box(0.2, 4.1, 3.6, 1.7, 'Swing-up', 'pumps energy into\nthe pendulum')
box(0.2, 0.5, 3.6, 1.7, 'Position control', 'holds the cart at $x_{ref}$')
box(9.5, 2.3, 4.4, 1.7, 'Balancing', 'controller under test\n(L1, L2, M1, M2, M3, N1)', True)

arrow((2.0, 6.75), (2.0, 5.8)); ax.text(2.2, 6.4, 'start ($Q2$: 0 to 1), from any mode', va='center')
arrow((3.8, 4.95), (9.5, 3.65))
ax.text(7.0, 5.0, r'$|\varphi| < 2^\circ$, handover window met', ha='center', va='center')
arrow((2.0, 4.1), (2.0, 2.2))
ax.text(2.2, 3.15, r'$|\varphi| < 2^\circ$, handover' + '\nwindow not met', va='center')
arrow((3.8, 1.75), (9.5, 2.95)); ax.text(6.9, 3.08, 'handover window met', ha='center', va='center')
arrow((9.5, 2.5), (3.8, 0.95), s.RED)
ax.text(7.6, 1.1, 'drop: ' + r'$|\varphi| \geq 20^\circ$ or $|x| \geq 150$ mm', ha='left', va='center', color=s.RED)
s.save(fig, OUT)
