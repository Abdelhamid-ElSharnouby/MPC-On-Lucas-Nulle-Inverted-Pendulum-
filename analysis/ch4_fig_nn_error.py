"""Figure for section 4.8: command of the network N1 against the command of its teacher M3.
Same independent set and same regions as nn/evaluate.py (Table 4.9). Takes about a minute;
the commands are then kept in nn_vs_m3.npz next to this script (delete it to recalculate)."""
import os
from multiprocessing import Pool

import numpy as np

import ch4_style as s
import common as c
import evaluate as ev

NET = os.path.join(s.REPO, 'nn', 'models', 'net_d2_m3.npz')
CACHE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'nn_vs_m3.npz')


def one(case):
    r = ev.run(('V1+', NET, case))['ol']                      # 'V1+' means "the teacher" there, i.e. M3
    net = c.NumpyNet(NET)
    return r['a'], r['a_free'], [net(z, q) for z, q in zip(r['Z'], r['r'])]


if __name__ == '__main__':
    if os.path.exists(CACHE):
        d = np.load(CACHE); a, af, an = d['a'], d['af'], d['an']
    else:
        with Pool() as p:
            R = p.map(one, ev.cases(), chunksize=2)
        a, af, an = (np.concatenate([np.array(r[i]) for r in R]) for i in range(3))
        np.savez_compressed(CACHE, a=a, af=af, an=an)
    sat = np.abs(a) >= 9.99
    free = ~sat & (np.abs(a - af) <= 0.1)
    soft = ~sat & ~free
    for n, k in (('no limit active', free), ('at +-10 m/s^2', sat), ('position limit', soft), ('all', a == a)):
        e = (an - a)[k]
        print(f'{n:16s} n = {k.sum():6d}  RMS {np.sqrt(np.mean(e**2)):.3f}  max {np.abs(e).max():.2f} m/s^2')

    fig, ax = s.figure(7.5, 1, 2)
    ax[0].plot([-10, 10], [-10, 10], color=s.GREY, lw=0.9, ls='--', zorder=1)
    # blue and red points are vector graphics; the 26 051 grey ones are an image with 600 dpi (small file)
    for k, col, mk, sz, al, lab in ((free, s.GREY, 'o', 2.5, 0.5, 'no limit active'),
                                    (sat, s.BLUE, 'o', 7, 0.6, r'M3 at $\pm$10 m/s$^2$'),
                                    (soft, s.RED, '^', 12, 1.0, 'position limit active')):
        kw = dict(color=col, marker=mk, s=sz, lw=0, alpha=al, rasterized=k is free, zorder=2)
        ax[0].scatter(a[k], an[k], label=lab, **kw)
        ax[1].scatter(a[k], (an - a)[k], **kw)
    ax[0].set(xlabel=r'command of M3 [m/s$^2$]', ylabel=r'command of N1 [m/s$^2$]', yticks=range(-10, 11, 5))
    ax[1].set(xlabel=r'command of M3 [m/s$^2$]', ylabel=r'difference N1 $-$ M3 [m/s$^2$]')
    for x in ax:
        x.set_xticks(range(-10, 11, 5)); x.set_xlim(-11, 11)
    ax[0].set_ylim(-11, 11)
    leg = fig.legend(loc='outside upper center', ncols=3, markerscale=1.8, handletextpad=0.2, columnspacing=1.4)
    for h in leg.legend_handles:
        h.set_alpha(1); h.set_rasterized(False)
    s.save(fig, 'ch4_nn_error.pdf')
