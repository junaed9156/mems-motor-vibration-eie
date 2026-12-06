"""Six-orientation static calibration of the MPU-6050 on the monitoring node.

The 18 recordings in raw/ were made with the retained vehicle firmware
(07_firmware/vehicle_logger: +-8 g, DLPF_CFG = 6, 100 Hz), three 30 s files per
orientation: z axis up (posZ), z axis down (negZ) and the board on four edges
rotated by about 90 deg about z (posX, posY, negX, negY: named after the axis
nearest to vertical; the edge positions are 22-39 deg off the ideal axes, see
orientation_summary.csv). The fit needs six distinct orientations, not exact
axis alignment.

Model: a = (a_l - b) / s, with a_l the logged vector, b the offset vector and
s the per-axis gain (logged / true). b and s are fitted by least squares to the
18 mean vectors under |a| = g0. The fit is then applied to the five vehicle
recordings in 05_vehicle_recordings.

Usage: python calibrate_static.py
"""
import json
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
G0 = 9.80665
AX = ['accX', 'accY', 'accZ']


def mean_vector(path):
    a = pd.read_csv(path)[AX].to_numpy(float)
    return a.mean(axis=0)


def residual(x, P):
    b, s = x[:3], x[3:]
    return np.linalg.norm((P - b) / s, axis=1) - G0


def fit(P):
    return least_squares(residual, np.r_[0, 0, 0, 1, 1, 1], args=(P,)).x


files = sorted((HERE / 'raw').glob('*.csv'))
labels = [f.stem.rsplit('_', 1)[0] for f in files]
P = np.array([mean_vector(f) for f in files])
x = fit(P)
b, s = x[:3], x[3:]
res = residual(x, P)

# leave-one-orientation-out spread
loo_b, loo_s = 0.0, 0.0
for lab in sorted(set(labels)):
    k = np.array([l != lab for l in labels])
    xl = fit(P[k])
    loo_b = max(loo_b, np.abs(xl[:3] - b).max())
    loo_s = max(loo_s, np.abs(xl[3:] - s).max())

# vehicle recordings: mean calibrated magnitude
veh = {}
for f in sorted((ROOT / '05_vehicle_recordings').glob('*.csv')):
    a = pd.read_csv(f)[AX].to_numpy(float)
    m = np.linalg.norm(a, axis=1)
    ok = np.abs(m - np.median(m)) < 0.3 * np.median(m)          # drop shifted frames
    ok &= np.r_[True, ~(np.diff(a, axis=0) == 0).all(axis=1)]   # drop repeated rows
    cal = (a[ok] - b) / s
    veh[f.stem] = {'logged_mean_magnitude_m_s2': round(float(m[ok].mean()), 3),
                   'calibrated_mean_magnitude_g0': round(float(np.linalg.norm(cal, axis=1).mean() / G0), 3)}

out = {
    'offset_m_s2': dict(zip('xyz', np.round(b, 4).tolist())),
    'offset_g0': dict(zip('xyz', np.round(b / G0, 4).tolist())),
    'gain_logged_over_true': dict(zip('xyz', np.round(s, 4).tolist())),
    'fit_rms_residual_m_s2': round(float(np.sqrt(np.mean(res ** 2))), 5),
    'calibrated_static_magnitudes_m_s2': [round(float(v), 3) for v in res + G0],
    'leave_one_orientation_out_max_change': {'offset_m_s2': round(loo_b, 3), 'gain': round(loo_s, 3)},
    'vehicle_recordings': veh,
}
(HERE / 'calibration_result.json').write_text(json.dumps(out, indent=2))
print(json.dumps(out, indent=2))
