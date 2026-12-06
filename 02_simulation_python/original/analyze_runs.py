"""
Daily checks (plan Section 9), spectral features and a run-wise classifier test
on the SIMULATED campaign.  Outputs CSV tables to ../results.

NOTE: classifier accuracy on simulated data only shows that the pipeline works.
It is NOT evidence about the real motor.
"""
import os, glob
import numpy as np
import pandas as pd
from scipy import signal, stats

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "..", "data")
RES = os.path.join(HERE, "..", "results")
G = 9.80665
os.makedirs(RES, exist_ok=True)


def load(fn):
    return pd.read_csv(os.path.join(DATA, fn))


def welch(x, fs=1000.0, nper=2048):
    f, p = signal.welch(x - np.mean(x), fs=fs, window="hann", nperseg=nper, noverlap=nper // 2)
    return f, np.sqrt(p)  # amplitude spectral density (units/sqrt(Hz))


def line_amp(x, f0, fs=1000.0, bw=1.5):
    """Peak amplitude near f0 from a Hann-windowed FFT (units of x)."""
    n = len(x)
    w = np.hanning(n)
    X = np.abs(np.fft.rfft((x - x.mean()) * w)) * 2 / w.sum()
    f = np.fft.rfftfreq(n, 1 / fs)
    m = (f > f0 - bw) & (f < f0 + bw)
    return X[m].max() if m.any() else np.nan


def daily_checks(meta):
    rows = []
    for _, r in meta.iterrows():
        d = load(r.file)
        dt = np.diff(d.t_us.values)
        mag = np.sqrt(d.ax_mps2 ** 2 + d.ay_mps2 ** 2 + d.az_mps2 ** 2)
        rows.append(dict(
            run_id=r.run_id,
            fs_measured_Hz=round(1e6 / dt.mean(), 2),
            max_gap_ms=dt.max() / 1000,
            gravity_mag_mps2=round(mag.mean(), 3),
            gravity_ok=abs(mag.mean() - G) < 0.5,
            on_16bit_steps=bool(np.allclose(d.ax_mps2 * 16384 / G, d.ax_raw, atol=0.01)),
            clipped_samples=int((d[["ax_raw", "ay_raw", "az_raw"]].abs() >= 32767).sum().sum()),
        ))
    return pd.DataFrame(rows)


def features(meta):
    rows = []
    for _, r in meta.iterrows():
        d = load(r.file)
        fr, fl = r.f_r_Hz, r.f_line_Hz
        feat = dict(run_id=r.run_id, condition=r.condition, label=r.fault_label, load_pct=r.load_pct,
                    repeat=r["repeat"])
        for ax in ("ay_mps2", "az_mps2"):
            x = d[ax].values
            xc = x - x.mean()
            tag = ax[:2]
            feat[f"{tag}_rms"] = xc.std()
            feat[f"{tag}_kurt"] = stats.kurtosis(xc)
            feat[f"{tag}_crest"] = np.abs(xc).max() / xc.std()
            feat[f"{tag}_A_fr"] = line_amp(x, fr)
            feat[f"{tag}_A_2fl"] = line_amp(x, 2 * fl)
            feat[f"{tag}_A_BPFO"] = line_amp(x, r.BPFO_Hz)
            feat[f"{tag}_A_BPFO_2x"] = line_amp(x, 2 * r.BPFO_Hz)
            feat[f"{tag}_A_sb_low"] = line_amp(x, 2 * fl - fr)
            feat[f"{tag}_A_sb_high"] = line_amp(x, 2 * fl + fr)
            # envelope of high-passed signal (bearing impulses) -> line at BPFO
            b, a = signal.butter(4, 100 / 500, "high")
            env = np.abs(signal.hilbert(signal.filtfilt(b, a, xc)))
            feat[f"{tag}_env_BPFO"] = line_amp(env, r.BPFO_Hz, bw=1.0)
        rows.append(feat)
    return pd.DataFrame(rows)


def classify(F):
    from sklearn.ensemble import RandomForestClassifier
    from sklearn.metrics import confusion_matrix, accuracy_score
    # 3 labels: normal / bearing_OR / ecc_static.  Run-wise split: repeat 3 is test
    X = F.drop(columns=["run_id", "condition", "label", "load_pct", "repeat"])
    y = F["label"]
    tr, te = F["repeat"] != 3, F["repeat"] == 3
    clf = RandomForestClassifier(300, random_state=0).fit(X[tr], y[tr])
    pred = clf.predict(X[te])
    labs = ["normal", "bearing_OR", "ecc_static"]
    cm = confusion_matrix(y[te], pred, labels=labs)
    imp = pd.Series(clf.feature_importances_, X.columns).sort_values(ascending=False)
    return labs, cm, accuracy_score(y[te], pred), imp


if __name__ == "__main__":
    meta = pd.read_csv(os.path.join(DATA, "run_metadata_SIM.csv"))
    chk = daily_checks(meta)
    chk.to_csv(os.path.join(RES, "daily_checks_SIM.csv"), index=False)
    print(chk.describe(include="all").T[["count", "mean", "min", "max"]].to_string())
    F = features(meta)
    F.to_csv(os.path.join(RES, "features_SIM.csv"), index=False)
    labs, cm, acc, imp = classify(F)
    pd.DataFrame(cm, index=labs, columns=labs).to_csv(os.path.join(RES, "confusion_SIM.csv"))
    imp.head(10).to_csv(os.path.join(RES, "feature_importance_SIM.csv"))
    print("test accuracy (repeat 3 held out):", acc)
    print(cm)
    print(imp.head(6))
