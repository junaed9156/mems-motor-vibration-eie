# Low-cost MEMS vibration monitoring of electric motors: code and data

Code, simulated data, vehicle recordings, static-test recordings, firmware and hardware files for the paper

> J. A. Antor and Q. Han, "Low-Cost MEMS Vibration Monitoring of Electric Motors: Simulation of Mount Compliance and Fault Detectability with an In-Vehicle Acquisition Test", *Elektronika ir Elektrotechnika* (submission #46216, under revision).

All fault results in the paper are simulated with assumed force amplitudes and mount properties. The vehicle and static-test recordings were made with the ESP32 + MPU-6050 node described in the paper.

## Contents

| Folder | What it holds | Used for in the paper |
|---|---|---|
| `01_simulation_matlab/` | `motor_study.m` (force-level model: SDOF motor on a stiff or compliant mount, excitation forces, sensor chain, indicators), helper scripts, Simulink models (`.slx`) and the output tables (`tables/*.csv`) | Section IV, Figs. 5–10, Table II (`tables/operating_conditions.csv`: all loads 0, 50, 100 %) |
| `02_simulation_python/original/` | Signal-level generator and run-level classification code of the submitted version | Pipeline consistency check (Section VI.D) |
| `02_simulation_python/revision/` | `simmodel.py` (Python port of `motor_study.m`, checked by `verify_port.py`), `analyses.py` (revised studies), `sens_F2.py`, `make_figs.py` | Revised Fig. 11, new Fig. 12, static vs. dynamic eccentricity, aliasing, F2 sensitivity |
| `03_revision_results/` | Result tables of the revised studies and the figure files | Section VI.D |
| `04_simulated_datasets/` | Two simulated data sets of 54 runs each (10 s, 1 kHz, node format): `force_level/` and `signal_level/`, with run metadata | Pipeline consistency check |
| `05_vehicle_recordings/` | Five normal-condition recordings on a 2024 GAC Toyota Camry 2.0 L Hybrid | Section V, VI.E, Table III |
| `06_static_test/` | 18 static recordings (six orientations x 3: posX, negX, posY, negY, posZ, negZ), `calibrate_static.py`, its output `calibration_result.json` and `orientation_summary.csv` | Sections V and VI.E |
| `07_firmware/vehicle_logger/` | PlatformIO source and the compiled `firmware.bin` used for the vehicle and static recordings (+-8 g, +-500 deg/s, DLPF_CFG = 6, SMPLRT_DIV = 9, 100 Hz, 115 200 baud) | Section V |
| `07_firmware/static_test_tool/` | Firmware and Python recorder written for the static test (raw counts, selectable range) | Static test procedure |
| `08_hardware/` | BOM, priced BOMs (`BOM_priced.csv`: LCSC prices checked 10 December 2026, node about USD 22 without assembly and shipping; `BOM_Pricelist.xlsx`: whole-board quote of RMB 140, about USD 20, with estimated per-part allocation), pick-and-place file, Gerber files (EasyEDA Pro) and board photos of the 50 mm round four-layer node | Section III.A |

## Revised studies (`02_simulation_python/revision/`)

| Command | Output in `03_revision_results/` | Content |
|---|---|---|
| `python verify_port.py` | printed comparison | Python port vs. MATLAB tables and AUCs of the submitted study |
| `python analyses.py A` | `A_auc_vs_fn.csv` | AUC of the bearing indicators against the stiff-mount natural frequency (Fig. 11(b)) |
| `python analyses.py B` | `B_min_detectable.csv`, `B_summary.csv` | Minimum detectable impulse J and eccentricity coefficient (Fig. 12) |
| `python analyses.py B2` | `B2_static_known_load.csv` | Static eccentricity with the load known |
| `python analyses.py C` | `C_aliasing.csv` | Continuous filter vs. sampling before the digital filter, with and without a housing mode |
| `python analyses.py D` | `D_ecc_nominal.csv` | Static vs. dynamic eccentricity at the nominal mounts (Fig. 11(a)) |
| `python analyses.py E` | `E_bearing_nominal.csv` | Bearing defects D1 and D2 at the nominal mounts (Fig. 11(a)) |
| `python ablation_fig11.py` | `G_ablation_fig11.csv` | Matched-seed check of the Fig. 11(b) dips: the five seed sets at 100 Hz and 200 Hz with and without F2 or F4 (Sec. VI.D, response R1.5) |
| `python sens_F2.py` | `F_sensitivity_F2.csv` | F2 scaled by 0.25 and 4, and load-independent F2 |
| `python make_figs.py` | `figures/fig11_rev.*`, `figures/fig12_rev.*` | Figures |

Requirements: Python 3.10 or later with `numpy`, `scipy`, `pandas`, `matplotlib` (`pip install -r requirements.txt`). The MATLAB scripts were written for MATLAB R2025a with Simulink and were also run in GNU Octave 8.4.

## Vehicle and static-test files

Columns: `timestamp` (ms), `accX`, `accY`, `accZ` (logged in m/s^2 with the +-8 g sensitivity), `gyrX`, `gyrY`, `gyrZ` (rad/s). The vehicle files are the raw streams; the cleaning steps are described in Section V of the paper. The vehicle files are unmodified raw streams (only renamed). Static-test files are named after the axis that points up: `posZ`/`negZ` (board flat, z up/down) and `posX`, `negX`, `posY`, `negY` (board on an edge; these four positions are 22–39° off the ideal axes, see `06_static_test/orientation_summary.csv`, which the fit does not require). The calibration model is a = (a_l - b) / s; `calibrate_static.py` reproduces the offsets, gains and calibrated vehicle magnitudes reported in the paper.

## Licence

Code: MIT licence (see `LICENSE`). Data, figures and hardware files: CC BY 4.0.

## Contact

- Code and data: Junaed Ahmed Antor, College of Mechanical Engineering, Yangzhou University, mh24142@stu.yzu.edu.cn, junaedm333@gmail.com
- Corresponding author: Qingzhen Han, College of Mechanical Engineering, Yangzhou University, hanqzh@yzu.edu.cn
