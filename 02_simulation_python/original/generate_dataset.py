"""
Generate the SIMULATED 54-run campaign following the measurement plan:
  NOR_A (day 1) 9 runs, BRG1 + BRG2 (day 2) 18 runs, ECC1 + ECC2 (day 3) 18 runs,
  NOR_B (day 4) 9 runs  ->  54 runs  (3 loads x 3 repeats per condition).

Usage:  python generate_dataset.py [--duration 10] [--out ../data]
Files:  R012_BRG1_L50_r2_SIM.csv  +  run_metadata_SIM.csv
"""
import argparse, os
import numpy as np
import pandas as pd
from motor_model import simulate_run, CONDITIONS

ORDER = [("NOR_A", 1), ("BRG1", 2), ("BRG2", 2), ("ECC1", 3), ("ECC2", 3), ("NOR_B", 4)]
LOADS = [0, 50, 100]
REPEATS = [1, 2, 3]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=10.0, help="seconds per run (plan: 300)")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(__file__), "..", "data"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    rows, rid = [], 0
    for cond, day in ORDER:
        for load in LOADS:
            for rep in REPEATS:
                rid += 1
                r = simulate_run(cond, load, a.duration, seed=rid * 31 + 5, remount=rep)
                fn = f"R{rid:03d}_{cond}_L{load}_r{rep}_SIM.csv"
                df = pd.DataFrame({
                    "t_us": r["t_us"],
                    "ax_raw": r["acc_raw"][0], "ay_raw": r["acc_raw"][1], "az_raw": r["acc_raw"][2],
                    "gx_raw": r["gyr_raw"][0], "gy_raw": r["gyr_raw"][1], "gz_raw": r["gyr_raw"][2],
                    "ax_mps2": r["acc"][0].round(5), "ay_mps2": r["acc"][1].round(5), "az_mps2": r["acc"][2].round(5),
                    "gx_dps": r["gyr"][0].round(4), "gy_dps": r["gyr"][1].round(4), "gz_dps": r["gyr"][2].round(4),
                })
                df.to_csv(os.path.join(a.out, fn), index=False)
                m = r["meta"]
                fs_meas = 1e6 / np.mean(np.diff(r["t_us"]))
                c = CONDITIONS[cond]
                rows.append(dict(
                    run_id=f"R{rid:03d}", file=fn, day=day, condition=cond, fault_label=m["label"],
                    fault_detail=m["detail"], fault_size_mm=c.get("size_mm", ""),
                    ecc_offset_mm=c.get("offset_mm", ""),
                    ecc_percent=round(c["offset_mm"] / 0.30 * 100, 1) if "offset_mm" in c else 0,
                    load_pct=load, repeat=rep, rpm_sim=round(m["rpm"], 1), f_r_Hz=round(m["fr"], 3),
                    f_line_Hz=round(m["fline"], 3), BPFO_Hz=m["BPFO"], BPFI_Hz=m["BPFI"],
                    BSF_Hz=m["BSF"], FTF_Hz=m["FTF"], duration_s=a.duration,
                    fs_nominal_Hz=1000, fs_measured_Hz=round(fs_meas, 2),
                    mount_tilt_deg=str(m["tilt_deg"]), data_source="SIMULATED"))
                print(fn)
    pd.DataFrame(rows).to_csv(os.path.join(a.out, "run_metadata_SIM.csv"), index=False)
    print("done:", rid, "runs")


if __name__ == "__main__":
    main()
