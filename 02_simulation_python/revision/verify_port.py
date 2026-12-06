"""Check the Python port against the MATLAB outputs of the submitted study."""
import numpy as np, pandas as pd
from scipy.signal import lfilter
import simmodel as sm

from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]

P = sm.params()
REF = str(ROOT / '01_simulation_matlab' / 'tables') + '/'
SC = [('NORMAL', dict(type='normal')), ('BRG_0p5mm', dict(type='bearing', idx=0)), ('BRG_1p0mm', dict(type='bearing', idx=1)),
      ('ECC_0p05mm', dict(type='ecc', pct=0.05 / 0.30 * 100)), ('ECC_0p10mm', dict(type='ecc', pct=0.10 / 0.30 * 100))]

def rms(x): return np.sqrt(np.mean((x - x.mean())**2))

# 1) operating conditions (6 s, discard first second)
ref = pd.read_csv(REF + 'operating_conditions.csv')
rows = []
for name, sc in SC:
    for load in P['loads']:
        rng = np.random.default_rng(1)
        t, F, info = sm.force_signal(P, sc, load, 6.0, rng)
        out = []
        for m in P['mounts']:
            k, c = sm.kc(P, m)
            b, a = sm.sdof_tf(P['m'], k, c, P['fs_sim'], 'ft'); FT = lfilter(b, a, F)
            b, a = sm.sdof_tf(P['m'], k, c, P['fs_sim'], 'acc'); ab = lfilter(b, a, F)
            y = sm.sensor_chain(ab, P, rng)
            out += [rms(FT[10000:]), rms(y[1000:])]
        r = ref[(ref.condition == name) & (ref.load_pct == load)].iloc[0]
        rows.append([name, int(load), out[0], r.rms_FT_bolted_N, out[2], r.rms_FT_isolator_N, out[1], r.rms_sensor_bolted_mps2, out[3], r.rms_sensor_isolator_mps2])
df = pd.DataFrame(rows, columns=['cond', 'load', 'FTs_py', 'FTs_ml', 'FTc_py', 'FTc_ml', 'As_py', 'As_ml', 'Ac_py', 'Ac_ml'])
pd.set_option('display.width', 200)
print(df.round(3).to_string(index=False))

# 2) detection study, nominal mounts, 60 windows per class
refd = pd.read_csv(REF + 'detection_results.csv')
for mi, m in enumerate(P['mounts']):
    feats = {}
    for name, sc in SC:
        rng = np.random.default_rng(1000 * mi + hash(name) % 997)
        feats[name] = np.array([sm.window_features(P, sc, m, P['loads'][(w + 1) % 3], rng) for w in range(60)])
    for name, col_b, col_p in [('BRG_0p5mm', 0, 1), ('BRG_1p0mm', 0, 1), ('ECC_0p05mm', 2, 3), ('ECC_0p10mm', 2, 3)]:
        print(m['name'], name, 'AUC amplitude %.3f  ratio %.3f  Ls %.3f' % (
            sm.auc_rank(feats[name][:, col_b], feats['NORMAL'][:, col_b]),
            sm.auc_rank(feats[name][:, col_p], feats['NORMAL'][:, col_p]),
            sm.auc_rank(feats[name][:, 4], feats['NORMAL'][:, 4])))
print(refd[['mount', 'fault', 'method', 'AUC']].to_string(index=False))
