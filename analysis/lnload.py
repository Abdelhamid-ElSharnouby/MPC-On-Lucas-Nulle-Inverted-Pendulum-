"""Load a Lucas-Nülle scope export (CSV, ';'-separated, UTF-16 or UTF-8) by column NAME.

The column order of the LN scope export follows the channel selection order and changes
between files, so columns are always looked up by the start of their header text.
"""
import csv
import numpy as np

CHANNELS = ['Time', 'aLQR', 'aMPC', 'x_dot', 'phi_dot', 'Balance', 'Phi', 'Pos', '_Set_Pos', 'qpIter']


def load(path, channels=CHANNELS):
    raw = open(path, 'rb').read()
    if raw[:2] in (b'\xff\xfe', b'\xfe\xff'):
        text = raw.decode('utf-16')
    else:
        text = raw.decode('utf-8-sig', errors='replace')
    rows = list(csv.reader(text.splitlines(), delimiter=';'))
    head = [c.strip() for c in rows[0]]
    out = {}
    for name in channels:
        idx = [k for k, c in enumerate(head) if c.startswith(name)]
        if not idx:
            continue
        i = idx[0]
        out[name] = np.array([float(r[i]) for r in rows[1:] if len(r) > i and r[i].strip() != ''])
    return out
