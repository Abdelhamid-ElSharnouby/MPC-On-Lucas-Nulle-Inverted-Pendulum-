"""Figure for section 4.1: labelled photo of the whole rig.
Positions are given in pixels of a 2576 x 1450 photo and are scaled to the real photo size, so the
script works with the original (4080 x 2296) too. Edit LABELS to change, move or remove a label.
The names follow the Lucas-Nuelle course SO2802-3H."""
import os
import sys

from matplotlib import patheffects
from PIL import Image, ImageOps

import ch4_style as s

# ---- settings ----
PHOTO = os.environ.get('RIG_PHOTO', r'C:\Users\20100\GIU\Bachelor Thesis\BT-Writing\figures\rig_photo.jpg')
WIDTH_CM = 15.9                       # full text width, because the whole setup is shown
W, H = 2576, 1450                     # photo size that the positions refer to
MARGIN = 150                          # white space below the photo for the last row of labels
LABELS = [                            # text, point (x, y), text centre x, text y, line starts at 'bottom' or 'top' of text
    ('PC', (385, 712), 385, 640, 'bottom'),
    ('Digital controller\nCO3620-2A', (1030, 612), 1010, 400, 'bottom'),
    ('Limit switch\noutputs', (1166, 648), 1310, 290, 'bottom'),
    ('Linear axis\nwith scale', (1420, 664), 1480, 440, 'bottom'),
    ('Cart', (1590, 612), 1690, 440, 'bottom'),
    ('Stepper motor', (1956, 560), 1956, 440, 'bottom'),
    ('Speed set-point\nand enable', (1160, 775), 1450, 925, 'top'),
    ('Pendulum', (1613, 945), 1570, 1100, 'top'),
    ('Position\nencoder', (1680, 822), 1815, 1020, 'top'),
    ('Angle\nencoder', (1768, 822), 2045, 940, 'top'),
    ('CAN bus input\n(angle)', (958, 822), 440, H + 20, 'top'),
    ('Shaft encoder\ninput (position)', (1012, 822), 810, H + 20, 'top'),
    ('Programming\nadapter (JTAG)', (1068, 860), 1180, H + 20, 'top'),
    ('USB\n(recording)', (1120, 820), 1530, H + 20, 'top'),
]
# ------------------

if not os.path.exists(PHOTO):
    sys.exit(f'Photo not found: {PHOTO}\nChange PHOTO at the top of this script.')
img = ImageOps.exif_transpose(Image.open(PHOTO)).convert('RGB')
w = WIDTH_CM/2.54
fig = s.plt.figure(figsize=(w, w*(H + MARGIN)/W))
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W); ax.set_ylim(H + MARGIN, 0); ax.axis('off')
ax.imshow(img, extent=(0, W, H, 0), interpolation='none', aspect='auto', zorder=1)
line_halo = [patheffects.withStroke(linewidth=2.4, foreground='white')]
text_halo = [patheffects.withStroke(linewidth=2.2, foreground='white')]
for txt, (x, y), xt, yt, start in LABELS:
    ax.plot([x, xt], [y, yt + (8 if start == 'bottom' else -8)], color=s.RED, lw=1.0, zorder=3, path_effects=line_halo)
    ax.plot(x, y, 'o', ms=3.6, color=s.RED, mec='white', mew=0.7, zorder=4)
    ax.text(xt, yt, txt, ha='center', va='bottom' if start == 'bottom' else 'top', linespacing=1.0,
            zorder=5, path_effects=text_halo)
s.save(fig, 'ch4_rig.pdf')
