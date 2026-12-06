"""
Synthetic (SIMULATED) vibration model for a 0.75 kW single-phase induction motor
measured with an ESP32 + MPU-6050 board (see Motor_Measurement_Plan_0.75kW.docx).

!!  Everything produced here is SIMULATED.  It is NOT measured data and must not
!!  be reported as an experimental result.  Use it to test code, plots and the
!!  analysis pipeline before the real recordings exist.

Model summary (all amplitudes are assumptions, tune them in PARAMS):
  healthy      : f_r, 2 f_r, 2 f_line (100 Hz, strong in single-phase motors), 4 f_line
  bearing (OR) : impulse train at BPFO (outer-race defect), amplitude ~ defect size,
                 each impulse excites a damped resonance inside the 184 Hz sensor band
  eccentricity : sidebands 2 f_line +/- f_r grow with eccentricity level,
                 100 Hz line grows slightly
  sensor       : DLPF 184 Hz (2nd-order), 1 kHz sampling, white noise, +/-2 g range,
                 16384 LSB/g, 16-bit rounding, micros() timestamps with jitter,
                 small mount tilt / scale / offset that change on every remount
"""
import numpy as np
from scipy import signal

G = 9.80665
FS = 1000.0

# ---- bearing 6204 geometry (plan, Section 2) ---------------------------------
BEARING = dict(nb=8, d=7.94, D=33.5, alpha_deg=0.0)

def bearing_freqs(fr, b=BEARING):
    nb, d, D, a = b["nb"], b["d"], b["D"], np.deg2rad(b["alpha_deg"])
    r = d / D * np.cos(a)
    return dict(
        BPFO=nb / 2 * fr * (1 - r),
        BPFI=nb / 2 * fr * (1 + r),
        BSF=D / (2 * d) * fr * (1 - (d / D * np.cos(a)) ** 2),
        FTF=fr / 2 * (1 - r),
    )

# ---- load -> speed (plan: 1470 rpm near no-load, 1400 rpm rated) -------------
RPM_AT_LOAD = {0: 1470.0, 50: 1435.0, 100: 1400.0}

# ---- tunable amplitudes (m/s^2 peak) ----------------------------------------
PARAMS = dict(
    a_fr=0.15, a_2fr=0.05, a_2fl=0.55, a_4fl=0.12,
    noise_rms=0.053,             # ~400 ug/rtHz * sqrt(184 Hz)
    bearing_amp={0.5: 0.25, 1.0: 0.60},   # impulse amplitude by defect size (mm)
    bearing_f_res=160.0, bearing_zeta=0.08,
    ecc_sb_amp={0.05: 0.12, 0.10: 0.28},  # sideband amplitude by offset (mm)
    air_gap_mm=0.30,
    gyro_noise=0.07,             # deg/s rms
)

CONDITIONS = {
    "NOR_A": dict(label="normal", detail="new bearings, start of campaign"),
    "BRG1":  dict(label="bearing_OR", size_mm=0.5, detail="outer race defect 0.5 mm"),
    "BRG2":  dict(label="bearing_OR", size_mm=1.0, detail="outer race defect 1.0 mm"),
    "ECC1":  dict(label="ecc_static", offset_mm=0.05, detail="static eccentricity, 0.05 mm offset"),
    "ECC2":  dict(label="ecc_static", offset_mm=0.10, detail="static eccentricity, 0.10 mm offset"),
    "NOR_B": dict(label="normal", detail="new bearings, end of campaign"),
}


def _dlpf(x, fc=184.0, fs=FS):
    b, a = signal.butter(2, fc / (fs / 2))
    return signal.lfilter(b, a, x)


def _impulse_train(t, f, rng, jitter=0.01):
    """impulse positions with ~1 % random slip (real bearings are not exact)."""
    n = len(t)
    imp = np.zeros(n)
    T = 1.0 / f
    tk = rng.uniform(0, T)
    while tk < t[-1]:
        i = int(round(tk * FS))
        if 0 <= i < n:
            imp[i] += 1.0
        tk += T * (1 + jitter * rng.standard_normal())
    return imp


def simulate_run(cond, load_pct, duration=10.0, seed=0, remount=0):
    """Return dict with timestamps, accel (m/s^2), gyro (deg/s) and metadata."""
    rng = np.random.default_rng(seed)
    P = PARAMS
    c = CONDITIONS[cond]
    n = int(duration * FS)
    t = np.arange(n) / FS

    rpm = RPM_AT_LOAD[load_pct] + rng.normal(0, 2.0)
    fr = rpm / 60.0
    fl = 50.0 + rng.normal(0, 0.03)
    lf = load_pct / 100.0
    bf = bearing_freqs(fr)

    ph = lambda: rng.uniform(0, 2 * np.pi)
    sig = np.zeros((3, n))       # x axial, y radial horizontal, z radial vertical
    # per-axis weights (radial > axial)
    w = np.array([0.35, 1.0, 0.8])

    # --- healthy components --------------------------------------------------
    a2fl = P["a_2fl"] * (0.8 + 0.4 * lf)
    for k in range(3):
        sig[k] += w[k] * (
            P["a_fr"] * np.sin(2 * np.pi * fr * t + ph())
            + P["a_2fr"] * np.sin(2 * np.pi * 2 * fr * t + ph())
            + a2fl * np.sin(2 * np.pi * 2 * fl * t + ph())
            + P["a_4fl"] * np.sin(2 * np.pi * 4 * fl * t + ph())
        )

    # --- faults ----------------------------------------------------------------
    if c["label"] == "bearing_OR":
        A = P["bearing_amp"][c["size_mm"]] * (0.8 + 0.4 * lf)
        imp = _impulse_train(t, bf["BPFO"], rng)
        wn = 2 * np.pi * P["bearing_f_res"]
        tt = np.arange(0, 0.12, 1 / FS)
        h = np.exp(-P["bearing_zeta"] * wn * tt) * np.sin(wn * tt)
        resp = A * np.convolve(imp, h)[:n]
        for k in range(3):
            sig[k] += w[k] * resp * rng.uniform(0.9, 1.1)
    elif c["label"] == "ecc_static":
        s = P["ecc_sb_amp"][c["offset_mm"]] * (0.7 + 0.3 * lf)
        for k in range(3):
            for sgn in (+1, -1):
                sig[k] += w[k] * s * np.sin(2 * np.pi * (2 * fl + sgn * fr) * t + ph())
            sig[k] += w[k] * 0.25 * s * np.sin(2 * np.pi * fr * t + ph())
            sig[k] += w[k] * 0.4 * s * np.sin(2 * np.pi * 2 * fl * t + ph())

    # --- sensor chain ----------------------------------------------------------
    sig = np.array([_dlpf(s) for s in sig])
    sig += rng.normal(0, P["noise_rms"], sig.shape)

    # mount-dependent gravity direction, scale, offset (new draw on each remount)
    mrng = np.random.default_rng(10_000 + seed * 7 + remount)
    tilt = np.deg2rad(mrng.normal(0, 1.5, 2))
    gvec = G * np.array([np.sin(tilt[0]), np.sin(tilt[1]), np.cos(tilt[0]) * np.cos(tilt[1])])
    scale = 1 + mrng.normal(0, 0.004, 3)
    off = mrng.normal(0, 0.05, 3)
    acc = (sig + gvec[:, None]) * scale[:, None] + off[:, None]

    # gyro: small rocking at 2 f_line and f_r, bias, noise
    gyr = np.zeros((3, n))
    for k in range(3):
        gyr[k] = (0.12 * np.sin(2 * np.pi * 2 * fl * t + ph())
                  + 0.05 * np.sin(2 * np.pi * fr * t + ph())
                  + 0.4 * (sig[k] - sig[k].mean()))
    gyr = np.array([_dlpf(g) for g in gyr])
    gyr += rng.normal(0, P["gyro_noise"], gyr.shape) + mrng.normal(0, 0.4, 3)[:, None]

    # quantise like the real sensor (+/-2 g, +/-250 deg/s)
    acc_raw = np.clip(np.round(acc / G * 16384), -32768, 32767).astype(np.int16)
    gyr_raw = np.clip(np.round(gyr * 131), -32768, 32767).astype(np.int16)
    acc_q = acc_raw / 16384 * G
    gyr_q = gyr_raw / 131.0

    # micros() timestamps with jitter
    ts = (np.cumsum(1000 + rng.integers(-6, 7, n)) + 5_000_000).astype(np.int64)

    return dict(
        t_us=ts, acc_raw=acc_raw, gyr_raw=gyr_raw, acc=acc_q, gyr=gyr_q,
        meta=dict(cond=cond, label=c["label"], detail=c["detail"], load_pct=load_pct,
                  rpm=rpm, fr=fr, fline=fl, tilt_deg=np.rad2deg(tilt).round(2).tolist(),
                  **{k: round(v, 3) for k, v in bf.items()}),
    )
