"""Shared style and paths of the Chapter 4 figures. Change colours, font and folders here.
Put this file and the ch4_fig_*.py scripts into <MPC repo>/analysis/."""
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

# ---- settings ---------------------------------------------------------------
FIG_DIR = r'C:\Users\20100\GIU\Bachelor Thesis\BT-Writing\figures'   # where the PDFs are saved
BLUE = (0.10, 0.30, 0.60)
RED = (0.80, 0.10, 0.10)
GREY = (0.50, 0.50, 0.50)
LIGHT = (0.85, 0.85, 0.85)          # grid lines
PALE = (0.86, 0.90, 0.96)           # filled areas (pale blue)
WIDTH_CM = 14.0                     # figure width; include it in LaTeX without a width
# -----------------------------------------------------------------------------

FIG_DIR = os.environ.get('FIG_DIR', FIG_DIR)
REPO = os.environ.get('MPC_REPO', os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(REPO, 'analysis'), os.path.join(REPO, 'nn')]

plt.rcParams.update({
    'font.family': 'serif', 'font.serif': ['Times New Roman', 'Liberation Serif', 'DejaVu Serif'],
    'mathtext.fontset': 'stix', 'font.size': 10, 'axes.titlesize': 10, 'axes.labelsize': 10,
    'xtick.labelsize': 10, 'ytick.labelsize': 10, 'legend.fontsize': 10, 'legend.frameon': False,
    'axes.spines.top': False, 'axes.spines.right': False, 'axes.linewidth': 0.7,
    'xtick.direction': 'out', 'ytick.direction': 'out', 'xtick.major.width': 0.7, 'ytick.major.width': 0.7,
    'axes.grid': True, 'grid.color': LIGHT, 'grid.linewidth': 0.6, 'axes.axisbelow': True,
    'lines.linewidth': 1.4, 'pdf.fonttype': 42, 'axes.unicode_minus': False})


def figure(height_cm, rows=1, cols=1, **kw):
    return plt.subplots(rows, cols, figsize=(WIDTH_CM/2.54, height_cm/2.54), layout='constrained', **kw)


def save(fig, name):
    path = os.path.join(FIG_DIR, name)
    try:
        fig.savefig(path, dpi=600)          # dpi only matters for point clouds
    except PermissionError:
        sys.exit(f'Cannot write {path}\nClose the PDF in your viewer and run the script again.')
    print('Saved', path)
