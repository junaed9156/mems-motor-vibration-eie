"""Matched-seed ablation for Fig. 11(b) (Sec. VI.D, response R1.5).

Reruns the five Fig. 11(b) seed sets of analyses.py task A at the stiff-mount natural
frequencies 100 Hz and 200 Hz, once with the nominal forces and once with one healthy
force line removed (F2 = 0 at 100 Hz, F4 = 0 at 200 Hz). The seeds are those of task A,
so the nominal rows reproduce 03_revision_results/A_auc_vs_fn.csv and the only change
between the paired rows is the removed force component.

Usage: python ablation_fig11.py   ->  03_revision_results/G_ablation_fig11.csv
"""
from pathlib import Path
import numpy as np, pandas as pd
import simmodel as sm

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / '03_revision_results' / 'G_ablation_fig11.csv'
NW = 60


def run(fn, rep, P):
    LOADS = P['loads']
    m = dict(fn=fn, zeta=0.05)
    base = 10000 * rep + int(fn)                       # identical to analyses.taskA
    def windows(scen, seed):
        rng = np.random.default_rng(seed)
        return np.array([sm.window_features(P, scen, m, LOADS[(w + 1) % 3], rng) for w in range(NW)])
    N = windows(dict(type='normal'), base + 1)
    out = {}
    for k, idx in (('D1', 0), ('D2', 1)):
        F = windows(dict(type='bearing', idx=idx), base + 2 + idx)
        out[k + '_Lo'] = sm.auc_rank(F[:, 0], N[:, 0])
        out[k + '_Ro'] = sm.auc_rank(F[:, 1], N[:, 1])
    return out


if __name__ == '__main__':
    rows = []
    for fn, removed in ((100., 'F2'), (200., 'F4')):
        for rep in range(5):
            for case in ('nominal', removed + '=0'):
                P = sm.params()
                if case != 'nominal':
                    P[removed] = 0.0
                rows.append(dict(fn=fn, case=case, rep=rep, **run(fn, rep, P)))
    d = pd.DataFrame(rows)
    d.to_csv(OUT, index=False)
    summ = d.groupby(['fn', 'case']).agg(['mean', 'min', 'max']).drop(columns='rep').round(3)
    print(summ.to_string())
