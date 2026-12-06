"""Python port of motor_study.m (force-level model, sensor chain, indicators).

Faithful to the MATLAB functions sdof_tf, tustin2, sensor_chain, force_signal,
detector_features, auc_rank. Random streams differ from MATLAB, so random-dependent
results agree statistically, not digit by digit.
Extensions for the revision (all off by default, so the default call reproduces
the submitted model):
  * ecc_model = 'paper' | 'static' | 'dynamic'   (Reviewer 1, issue 1)
  * chain     = 'butter' | 'digital'             (Reviewer 1, issue 3)
"""
import numpy as np
from scipy.linalg import expm
from scipy.signal import lfilter

G = 9.80665


def params():
    P = dict(G=G, m=11.0, m_rot=3.5, Giso=0.0063, fline=50.0,
             rpm_load=np.array([1470., 1435., 1400.]), loads=np.array([0., 50., 100.]),
             F2=6.0, F4=1.3, nb=8, d=7.94, D=33.5, J=[0.004, 0.010],
             ecc_N_per_pct=0.10, air_gap_mm=0.30,
             mounts=[dict(name='stiff', fn=150., zeta=0.05), dict(name='compliant', fn=10., zeta=0.15)],
             board_fn=1500., board_zeta=0.02, noise_rms=0.053, dlpf_hz=184.,
             fs_sim=10000, fs_out=1000)
    P['lsb'] = G / 16384
    return P


def kc(P, mount, m=None):
    m = P['m'] if m is None else m
    k = m * (2 * np.pi * mount['fn']) ** 2
    c = 2 * mount['zeta'] * np.sqrt(k * m)
    return k, c


def sdof_tf(m, k, c, fs, out):
    dt = 1.0 / fs
    A = np.array([[0, 1], [-k / m, -c / m]]); B = np.array([0, 1 / m])
    Ad = expm(A * dt)
    Bd = np.linalg.solve(A, (Ad - np.eye(2)) @ B)
    if out == 'acc':
        C = [-k / m, -c / m]; D = 1 / m
    elif out == 'ft':
        C = [k, c]; D = 0.0
    else:
        C = [1, 0]; D = 0.0
    den1 = -(Ad[0, 0] + Ad[1, 1]); den0 = Ad[0, 0] * Ad[1, 1] - Ad[0, 1] * Ad[1, 0]
    n1 = C[0] * Bd[0] + C[1] * Bd[1]
    n0 = (-C[0] * Ad[1, 1] * Bd[0] + C[0] * Ad[0, 1] * Bd[1]
          + C[1] * Ad[1, 0] * Bd[0] - C[1] * Ad[0, 0] * Bd[1])
    return np.array([D, n1 + D * den1, n0 + D * den0]), np.array([1, den1, den0])


def tustin2(num, den, fs):
    c = 2 * fs
    num = [0] * (3 - len(num)) + list(num); den = [0] * (3 - len(den)) + list(den)
    B0 = num[0] * c**2 + num[1] * c + num[2]; B1 = 2 * (num[2] - num[0] * c**2); B2 = num[0] * c**2 - num[1] * c + num[2]
    A0 = den[0] * c**2 + den[1] * c + den[2]; A1 = 2 * (den[2] - den[0] * c**2); A2 = den[0] * c**2 - den[1] * c + den[2]
    return np.array([B0, B1, B2]) / A0, np.array([1, A1 / A0, A2 / A0])


def sensor_chain(a_body, P, rng, chain='butter', fs_in=None):
    """board mode -> low-pass -> 1 kHz -> noise -> 16-bit, as in motor_study.m.
    chain='digital': board mode at fs_in, then the MPU-6050 behaviour as documented:
    the ADC samples at the internal rate (1 kHz for DLPF_CFG=1) and the DLPF is a
    digital filter acting on those samples, so content above 500 Hz aliases before
    the filter. Modelled as: sample-and-hold at 1 kHz (no anti-alias filter) then a
    2nd-order Butterworth designed digitally at 1 kHz with 184 Hz cut-off."""
    fs_in = P['fs_sim'] if fs_in is None else fs_in
    wb = 2 * np.pi * P['board_fn']; zb = P['board_zeta']
    b1, a1 = tustin2([2 * zb * wb, wb**2], [1, 2 * zb * wb, wb**2], fs_in)
    x = lfilter(b1, a1, a_body)
    step = int(round(fs_in / P['fs_out']))
    if chain == 'butter':
        wc = 2 * np.pi * P['dlpf_hz']
        b2, a2 = tustin2([wc**2], [1, np.sqrt(2) * wc, wc**2], fs_in)
        x = lfilter(b2, a2, x)[::step]
    else:
        x = x[::step]                                    # internal ADC sampling, aliasing included
        fo = P['fs_out']; wc = 2 * fo * np.tan(np.pi * P['dlpf_hz'] / fo)   # prewarped
        b2, a2 = tustin2([wc**2], [1, np.sqrt(2) * wc, wc**2], fo)
        x = lfilter(b2, a2, x)
    x = x + P['noise_rms'] * rng.standard_normal(x.size)
    y = np.round(x / P['lsb']) * P['lsb']
    return np.clip(y, -2 * G, 2 * G)


def bearing_freqs(P, fr):
    r = P['d'] / P['D']
    return dict(BPFO=P['nb'] / 2 * fr * (1 - r), BPFI=P['nb'] / 2 * fr * (1 + r))


def force_signal(P, scen, load, dur, rng, J=None, kappa=None, ecc_model='paper', fs=None):
    """scen: 'normal' | 'bearing' | 'ecc'. J (N s) and kappa (N per %) override the
    nominal fault amplitudes; ecc offset is given by scen_offset_mm in kappa form:
    for 'ecc' pass pct (eccentricity in %) through the 'pct' key of scen dict."""
    fs = P['fs_sim'] if fs is None else fs
    n = int(round(dur * fs)); t = np.arange(n) / fs
    lf = load / 100
    rpm = np.interp(load, P['loads'], P['rpm_load']) + 2 * rng.standard_normal()
    fl = P['fline'] + 0.03 * rng.standard_normal()
    fr = rpm / 60; wr = 2 * np.pi * fr
    ph = 2 * np.pi * rng.random(8)
    phase_r = wr * t
    Fu = P['m_rot'] * P['Giso'] * wr * np.sin(phase_r + ph[0])
    Fe = P['F2'] * (0.8 + 0.4 * lf) * np.sin(2 * np.pi * 2 * fl * t + ph[1]) + P['F4'] * np.sin(2 * np.pi * 4 * fl * t + ph[2])
    F = Fu + Fe
    bf = bearing_freqs(P, fr)
    info = dict(rpm=rpm, fr=fr, fline=fl, BPFO=bf['BPFO'])
    typ = scen['type']
    if typ == 'bearing':
        Jv = (P['J'][scen['idx']] if J is None else J) * (0.8 + 0.4 * lf)
        imp = np.zeros(n); T0 = 1 / bf['BPFO']; tk = rng.random() * T0
        while tk < dur:
            i = int(round(tk * fs))
            if i < n:
                imp[i] += Jv * fs
            tk += T0 * (1 + 0.01 * rng.standard_normal())
        F = F + imp
    elif typ == 'ecc':
        pct = scen['pct']
        kap = P['ecc_N_per_pct'] if kappa is None else kappa
        s = kap * pct * (0.7 + 0.3 * lf)
        if ecc_model == 'paper':          # submitted Eq. (8)
            F = F + (s * np.sin(2 * np.pi * (2 * fl + fr) * t + ph[3]) + s * np.sin(2 * np.pi * (2 * fl - fr) * t + ph[4])
                     + 0.25 * s * np.sin(phase_r + ph[5]) + 0.4 * s * np.sin(2 * np.pi * 2 * fl * t + ph[1] + 0.7))
        elif typ == 'ecc' and ecc_model == 'static':
            # static eccentricity: stationary air-gap minimum -> force stationary in space,
            # pulsating at 2 f_l. Adds in phase with the healthy 2 f_l component; no f_r sidebands.
            F = F + s * np.sin(2 * np.pi * 2 * fl * t + ph[1])
        elif ecc_model == 'dynamic':
            # dynamic eccentricity: air-gap minimum rotates with the rotor -> 2 f_l modulated
            # at f_r: sidebands 2 f_l +/- f_r, plus a once-per-revolution UMP component at f_r.
            F = F + (s * np.sin(2 * np.pi * (2 * fl + fr) * t + ph[3]) + s * np.sin(2 * np.pi * (2 * fl - fr) * t + ph[4])
                     + 0.25 * s * np.sin(phase_r + ph[5]))
    return t, F, info


def detector_features(y, info, fs):
    y = y - y.mean(); n = y.size
    w = 0.5 - 0.5 * np.cos(2 * np.pi * np.arange(n) / (n - 1))
    X = np.abs(np.fft.fft(y * w)) * 2 / w.sum(); fx = np.arange(n) * fs / n
    la = lambda f0: X[np.abs(fx - f0) <= 1.5].max()
    A_bpfo = la(info['BPFO'])
    Y = np.fft.fft(y); h = np.zeros(n); h[0] = 1; h[1:n // 2] = 2
    if n % 2 == 0:
        h[n // 2] = 1
    Yh = Y * h; Yh[(fx < 100) & (fx >= 0)] = 0; Yh[fx > fs / 2] = 0
    env = np.abs(np.fft.ifft(Yh)); env = env - env.mean()
    E = np.abs(np.fft.fft(env * w)) * 2 / w.sum()
    lae = lambda f0: E[np.abs(fx - f0) <= 1.0].max()
    med = np.median(E[(fx > 5) & (fx < 200)])
    envSNR = (lae(info['BPFO']) + lae(2 * info['BPFO'])) / (2 * med)
    A2 = la(2 * info['fline'])
    medx = np.median(X[(fx > 60) & (fx < 140)])
    Ls = 0.5 * (la(2 * info['fline'] - info['fr']) + la(2 * info['fline'] + info['fr']))
    sb = Ls / medx
    return np.array([A_bpfo, envSNR, A2, sb, Ls])


def auc_rank(pos, neg):
    pos = np.asarray(pos)[:, None]; neg = np.asarray(neg)[None, :]
    return ((pos > neg).sum() + 0.5 * (pos == neg).sum()) / (pos.size * neg.size)


def window_features(P, scen, mount, load, rng, dur=2.5, J=None, kappa=None, ecc_model='paper',
                    chain='butter', fs=None, perturb=True):
    """One detection window exactly as detection_study in motor_study.m."""
    fs = P['fs_sim'] if fs is None else fs
    k0, c0 = kc(P, mount)
    mk = 1 + 0.03 * rng.standard_normal() if perturb else 1.0
    mc = 1 + 0.10 * rng.standard_normal() if perturb else 1.0
    t, F, info = force_signal(P, scen, load, dur, rng, J=J, kappa=kappa, ecc_model=ecc_model, fs=fs)
    b, a = sdof_tf(P['m'], k0 * mk, c0 * mc, fs, 'acc')
    ab = lfilter(b, a, F)
    y = sensor_chain(ab, P, rng, chain=chain, fs_in=fs)
    y = y[int(round(0.5 * P['fs_out'])):]
    return detector_features(y, info, P['fs_out'])
