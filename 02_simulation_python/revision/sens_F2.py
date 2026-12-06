import numpy as np, pandas as pd, simmodel as sm
from multiprocessing import Pool
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]

P0 = sm.params(); L = P0['loads']
def run(a):
    case, mname, m, rep = a
    P = dict(P0)
    if case == 'F2x4': P['F2'] = 24.0
    if case == 'F2x0.25': P['F2'] = 1.5
    import simmodel
    flat = case == 'flat'
    rng = np.random.default_rng(300 + rep * 7 + (0 if mname == 'stiff' else 1))
    def feats(scen, model='paper'):
        out = []
        for w in range(60):
            if flat:  # 2fl amplitude independent of load: mimic by F2*(0.8+0.4*lf) = 6 N -> set F2 = 6/(0.8+0.4*lf)
                lf = L[(w + 1) % 3] / 100; P['F2'] = 6.0 / (0.8 + 0.4 * lf)
            out.append(sm.window_features(P, scen, m, L[(w + 1) % 3], rng, ecc_model=model))
        return np.array(out)
    N = feats(dict(type='normal'))
    r = dict(case=case, mount=mname, rep=rep)
    D1 = feats(dict(type='bearing', idx=0)); r['D1_Lo'] = sm.auc_rank(D1[:, 0], N[:, 0]); r['D1_Ro'] = sm.auc_rank(D1[:, 1], N[:, 1])
    Ed = feats(dict(type='ecc', pct=16.7)); r['E1dyn_Ls'] = sm.auc_rank(Ed[:, 4], N[:, 4]); r['E1dyn_L2'] = sm.auc_rank(Ed[:, 2], N[:, 2])
    Es = feats(dict(type='ecc', pct=16.7), 'static'); r['E1st_L2'] = sm.auc_rank(Es[:, 2], N[:, 2])
    return r
ms = [('stiff', dict(fn=150., zeta=0.05)), ('compliant', dict(fn=10., zeta=0.15))]
jobs = [(c, n, m, k) for c in ('nominal', 'F2x4', 'F2x0.25', 'flat') for n, m in ms for k in range(3)]
with Pool(2) as p: res = p.map(run, jobs)
d = pd.DataFrame(res); d.to_csv(str(ROOT / '03_revision_results' / 'F_sensitivity_F2.csv'), index=False)
print(d.groupby(['mount', 'case']).mean(numeric_only=True).drop(columns='rep').round(2))
