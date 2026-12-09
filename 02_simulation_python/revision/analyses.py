"""New simulations for the EiE revision (Reviewer 1 major issues 1-3, minor issue 1).

Uses simmodel.py (verified port of motor_study.m). Results -> 03_revision_results/*.csv
Usage: python analyses.py A|B|B2|C|D|E
"""
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
import sys, json, time
import numpy as np, pandas as pd
from multiprocessing import Pool
from scipy.signal import lfilter
import simmodel as sm

P = sm.params()
OUT = str(ROOT / '03_revision_results') + '/'
LOADS = P['loads']
NW = 60
EPS1 = 0.05 / 0.30 * 100          # E1 eccentricity, %

def windows(mount, scen, nw, seed, **kw):
    rng = np.random.default_rng(seed)
    return np.array([sm.window_features(P, scen, mount, LOADS[(w + 1) % 3], rng, **kw) for w in range(nw)])

def auc(pos, neg):
    return sm.auc_rank(pos, neg)

# ---------- A: Fig. 11(b) reproduction, AUC vs stiff-mount fn ----------
def taskA(args):
    fn, rep = args
    m = dict(fn=fn, zeta=0.05)
    base = 10000 * rep + int(fn)
    N = windows(m, dict(type='normal'), NW, base + 1)
    out = dict(fn=fn, rep=rep)
    for k, idx in (('D1', 0), ('D2', 1)):
        F = windows(m, dict(type='bearing', idx=idx), NW, base + 2 + idx)
        out[k + '_Lo'] = auc(F[:, 0], N[:, 0]); out[k + '_Ro'] = auc(F[:, 1], N[:, 1])
    return out

# ---------- B: minimum detectable J and kappa_e vs mount ----------
JGRID = np.array([0.25, 0.35, 0.5, 0.7, 1, 1.4, 2, 2.8, 4, 5.6, 8, 11, 16, 22, 32]) * 1e-3    # N s
KGRID = np.array([0.0025, 0.0035, 0.005, 0.007, 0.01, 0.014, 0.02, 0.028, 0.04, 0.056, 0.08, 0.11, 0.16, 0.22, 0.32, 0.45, 0.64])  # N per %

def taskB(args):
    mount, rep = args
    base = 777 * rep + int(mount['fn'] * 10)
    N = windows(mount, dict(type='normal'), NW, base)
    rows = []
    for J in JGRID:
        F = windows(mount, dict(type='bearing', idx=0), NW, base + 11, J=J)
        rows.append(dict(fn=mount['fn'], zeta=mount['zeta'], rep=rep, fault='bearing', amp=J,
                         Lo=auc(F[:, 0], N[:, 0]), Ro=auc(F[:, 1], N[:, 1])))
    for model in ('paper', 'static'):
        for K in KGRID:
            F = windows(mount, dict(type='ecc', pct=EPS1), NW, base + 23, kappa=K, ecc_model=model)
            rows.append(dict(fn=mount['fn'], zeta=mount['zeta'], rep=rep, fault='ecc_' + ('dynamic' if model == 'paper' else model), amp=K,
                             L2=auc(F[:, 2], N[:, 2]), Rs=auc(F[:, 3], N[:, 3]), Ls=auc(F[:, 4], N[:, 4])))
    return rows

# ---------- B2: static eccentricity with the load known (per-load ROC) ----------
def taskB2(args):
    mount, rep = args
    rows = []
    for li, load in enumerate(LOADS):
        rngN = np.random.default_rng(5000 + 100 * rep + li)
        N = np.array([sm.window_features(P, dict(type='normal'), mount, load, rngN) for _ in range(NW)])
        for K in KGRID:
            rngF = np.random.default_rng(9000 + 100 * rep + li)
            F = np.array([sm.window_features(P, dict(type='ecc', pct=EPS1), mount, load, rngF, kappa=K, ecc_model='static') for _ in range(NW)])
            rows.append(dict(fn=mount['fn'], rep=rep, load=load, amp=K, L2=auc(F[:, 2], N[:, 2])))
    return rows

# ---------- C: aliasing (digital DLPF, housing resonance) ----------
def window_alias2(mount, scen, load, rng, chain, fh, fs=40000, mh=0.3, zh=0.03):
    """Body response through the mount + a local housing mode driven by the defect impacts."""
    k0, c0 = sm.kc(P, mount)
    mk = 1 + 0.03 * rng.standard_normal(); mc = 1 + 0.10 * rng.standard_normal()
    st = rng.bit_generator.state
    t, F, info = sm.force_signal(P, scen, load, 2.5, rng, fs=fs)
    rng2 = np.random.default_rng(); rng2.bit_generator.state = st
    _, Fh, _ = sm.force_signal(P, dict(type='normal'), load, 2.5, rng2, fs=fs)   # same draws, healthy part
    imp = F - Fh if scen['type'] == 'bearing' else np.zeros_like(F)
    b, a = sm.sdof_tf(P['m'], k0 * mk, c0 * mc, fs, 'acc'); ab = lfilter(b, a, F)
    if fh:
        kh = mh * (2 * np.pi * fh) ** 2; ch = 2 * zh * np.sqrt(kh * mh)
        bh, ah = sm.sdof_tf(mh, kh, ch, fs, 'acc')
        ab = ab + lfilter(bh, ah, imp)
    y = sm.sensor_chain(ab, P, rng, chain=chain, fs_in=fs)
    y = y[int(round(0.5 * P['fs_out'])):]
    return sm.detector_features(y, info, P['fs_out'])

def taskC(args):
    mname, mount, fh, chain, rep = args
    seed = 31 * rep + int(fh or 0) + (0 if chain == 'butter' else 7)
    rng = np.random.default_rng(seed)
    N = np.array([window_alias2(mount, dict(type='normal'), LOADS[(w + 1) % 3], rng, chain, fh) for w in range(NW)])
    F = np.array([window_alias2(mount, dict(type='bearing', idx=0), LOADS[(w + 1) % 3], rng, chain, fh) for w in range(NW)])
    return dict(mount=mname, fh=fh or 0, chain=chain, rep=rep, Lo=auc(F[:, 0], N[:, 0]), Ro=auc(F[:, 1], N[:, 1]),
                Ro_N_med=float(np.median(N[:, 1])), Ro_F_med=float(np.median(F[:, 1])))

if __name__ == '__main__':
    import os; os.makedirs(OUT, exist_ok=True)
    which = sys.argv[1]
    t0 = time.time()
    with Pool(2) as pool:
        if which == 'A':
            fns = [60, 80, 100, 110, 120, 130, 150, 175, 200, 225, 250, 300, 350, 400]
            res = pool.map(taskA, [(fn, r) for fn in fns for r in range(5)])
            pd.DataFrame(res).to_csv(OUT + 'A_auc_vs_fn.csv', index=False)
        elif which == 'B':
            mounts = [dict(fn=10., zeta=0.15)] + [dict(fn=f, zeta=0.05) for f in (60., 100., 150., 200., 250., 300., 400.)]
            res = pool.map(taskB, [(m, r) for m in mounts for r in range(3)])
            pd.DataFrame([x for rr in res for x in rr]).to_csv(OUT + 'B_min_detectable.csv', index=False)
        elif which == 'B2':
            mounts = [dict(fn=10., zeta=0.15), dict(fn=150., zeta=0.05)]
            res = pool.map(taskB2, [(m, r) for m in mounts for r in range(3)])
            pd.DataFrame([x for rr in res for x in rr]).to_csv(OUT + 'B2_static_known_load.csv', index=False)
        elif which == 'C':
            mounts = [('stiff', dict(fn=150., zeta=0.05)), ('compliant', dict(fn=10., zeta=0.15))]
            jobs = [(n, m, fh, ch, r) for (n, m) in mounts for fh in (None, 1300., 2200., 3400.) for ch in ('butter', 'digital') for r in range(3)]
            res = pool.map(taskC, jobs)
            pd.DataFrame(res).to_csv(OUT + 'C_aliasing.csv', index=False)
    print(which, 'done in %.0f s' % (time.time() - t0))

# ---------- D: nominal static vs dynamic eccentricity (replaces E1/E2 rows of Fig. 11a) ----------
def taskD(args):
    mname, mount, model, eps, rep = args
    base = 4242 + 100 * rep + int(eps) + (0 if model == 'paper' else 50) + (0 if mname == 'stiff' else 3)
    N = windows(mount, dict(type='normal'), NW, base)
    F = windows(mount, dict(type='ecc', pct=eps), NW, base + 1, ecc_model=model)
    return dict(mount=mname, model='dynamic' if model == 'paper' else 'static', eps=round(eps, 1), rep=rep,
                L2=auc(F[:, 2], N[:, 2]), Ls=auc(F[:, 4], N[:, 4]), Rs=auc(F[:, 3], N[:, 3]))

if __name__ == '__main__' and sys.argv[1] == 'D':
    mounts = [('stiff', dict(fn=150., zeta=0.05)), ('compliant', dict(fn=10., zeta=0.15))]
    with Pool(2) as pool:
        res = pool.map(taskD, [(n, m, mo, e, r) for (n, m) in mounts for mo in ('paper', 'static')
                                for e in (0.05 / 0.3 * 100, 0.10 / 0.3 * 100) for r in range(10)])
    pd.DataFrame(res).to_csv(OUT + 'D_ecc_nominal.csv', index=False)
    print('D done')

# ---------- E: nominal bearing defects at the two nominal mounts (bearing rows of Fig. 11(a)) ----------
def taskE(args):
    mname, mount, rep = args
    base = 6060 + 100 * rep + (0 if mname == 'stiff' else 3)
    N = windows(mount, dict(type='normal'), NW, base)
    rows = []
    for k, idx in (('D1', 0), ('D2', 1)):
        F = windows(mount, dict(type='bearing', idx=idx), NW, base + 1 + idx)
        rows.append(dict(mount=mname, fault=k, rep=rep, Lo=auc(F[:, 0], N[:, 0]), Ro=auc(F[:, 1], N[:, 1])))
    return rows

if __name__ == '__main__' and sys.argv[1] == 'E':
    mounts = [('stiff', dict(fn=150., zeta=0.05)), ('compliant', dict(fn=10., zeta=0.15))]
    with Pool(2) as pool:
        res = pool.map(taskE, [(n, m, r) for (n, m) in mounts for r in range(10)])
    pd.DataFrame([x for rr in res for x in rr]).to_csv(OUT + 'E_bearing_nominal.csv', index=False)
    print('E done')
