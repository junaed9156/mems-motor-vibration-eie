"""
HD figures (300 dpi, large fonts) for the SIMULATED campaign.
Every figure carries a 'SIMULATED DATA' tag so it cannot be mistaken for measurements.
"""
import os
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Circle
from mpl_toolkits.mplot3d import Axes3D  # noqa
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from analyze_runs import welch, load, DATA, RES

HERE = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(HERE, "..", "figures")
os.makedirs(FIG, exist_ok=True)

plt.rcParams.update({
    "figure.dpi": 100, "savefig.dpi": 300, "font.size": 14, "axes.titlesize": 16,
    "axes.labelsize": 14, "legend.fontsize": 12, "xtick.labelsize": 12, "ytick.labelsize": 12,
    "axes.grid": True, "grid.alpha": 0.3, "font.family": "DejaVu Sans",
})
C = {"normal": "#1f77b4", "bearing_OR": "#d62728", "ecc_static": "#2ca02c"}
NAME = {"normal": "Normal", "bearing_OR": "Bearing damage (outer race)", "ecc_static": "Static eccentricity"}
meta = pd.read_csv(os.path.join(DATA, "run_metadata_SIM.csv"))


def tag(fig):
    fig.text(0.995, 0.005, "SIMULATED DATA - not measured", ha="right", va="bottom",
             fontsize=10, color="#b00020", style="italic")


def pick(cond, load, rep=1):
    r = meta[(meta.condition == cond) & (meta.load_pct == load) & (meta["repeat"] == rep)].iloc[0]
    return r, load_csv(r.file)


def load_csv(fn):
    return load(fn)


# ---------------------------------------------------------------- 1 block diagram
def fig_block():
    fig, ax = plt.subplots(figsize=(17, 7.5))
    ax.set_xlim(0, 17.6); ax.set_ylim(-0.2, 7.3); ax.axis("off"); ax.grid(False)

    def box(x, y, w, h, text, fc):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.05", fc=fc, ec="k", lw=1.5))
        ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=14)

    def arr(x1, y1, x2, y2, t="", dx=0.0, dy=0.25, ha="center"):
        ax.add_patch(FancyArrowPatch((x1, y1), (x2, y2), arrowstyle="-|>", mutation_scale=24, lw=2.2))
        if t:
            ax.text((x1 + x2) / 2 + dx, (y1 + y2) / 2 + dy, t, ha=ha, va="bottom", fontsize=13)

    box(0.2, 2.6, 3.4, 1.6, "0.75 kW single-phase\ninduction motor\n240 V, 50 Hz, 1400 rpm", "#fde9c9")
    box(0.45, 5.1, 2.9, 1.1, "Optical tachometer\n(true rpm)", "#e3e3e3")
    box(0.45, 0.2, 2.9, 1.1, "Load\n(brake / generator)", "#e3e3e3")
    box(5.4, 2.6, 2.9, 1.6, "MPU-6050\n3-axis accel + gyro\n+/-2 g, DLPF 184 Hz", "#cfe3f7")
    box(10.2, 2.6, 3.0, 1.6, "ESP32-WROOM-32D\n1 kHz sampling\nmicros() timestamps", "#d4efd4")
    box(15.0, 2.6, 2.4, 1.6, "Laptop logger\n(Python)\nraw CSV", "#f3d6f3")
    box(10.2, 0.2, 7.2, 1.1, "MATLAB / Simulink + Python:\nFFT, envelope, features, classifier", "#fff3b0")
    arr(1.9, 1.3, 1.9, 2.6, "load", dx=0.15, dy=-0.2, ha="left")
    arr(1.9, 5.1, 1.9, 4.2, "rpm", dx=0.15, dy=-0.1, ha="left")
    arr(3.6, 3.4, 5.4, 3.4, "vibration")
    arr(8.3, 3.4, 10.2, 3.4, "I2C 400 kHz")
    arr(13.2, 3.4, 15.0, 3.4)
    ax.text(14.1, 3.65, "USB serial", ha="center", va="bottom", fontsize=12)
    ax.text(14.1, 3.15, "921600 baud", ha="center", va="top", fontsize=12)
    arr(16.2, 2.6, 16.2, 1.3)
    ax.text(6.85, 4.45, "x axial, y radial horizontal,\nz radial vertical", ha="center", va="bottom",
            fontsize=12, color="#444")
    ax.text(8.8, 6.8, "Measurement chain (sensor bolted to drive-end shield)", ha="center",
            fontsize=18, weight="bold")
    tag(fig)
    fig.savefig(os.path.join(FIG, "fig01_block_diagram.png"), bbox_inches="tight")
    plt.close(fig)


# ---------------------------------------------------------------- 2 time waveforms
def fig_time():
    fig, axs = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    for ax, cond in zip(axs, ["NOR_A", "BRG2", "ECC2"]):
        r, d = pick(cond, 100)
        t = (d.t_us - d.t_us.iloc[0]) / 1e6
        m = t < 0.6
        y = d.ay_mps2 - d.ay_mps2.mean()
        ax.plot(t[m], y[m], color=C[r.fault_label], lw=1.3)
        ax.set_ylabel("a_y (m/s$^2$)")
        ax.set_title(f"{NAME[r.fault_label]}  |  {r.fault_detail}  |  100 % load", loc="left")
    axs[-1].set_xlabel("Time (s)")
    tag(fig)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "fig02_time_waveforms.png"), bbox_inches="tight")
    plt.close(fig)


# ---------------------------------------------------------------- 3 spectra
def fig_spectra():
    fig, axs = plt.subplots(3, 1, figsize=(12, 11), sharex=True)
    for ax, (cond, lab) in zip(axs, [("NOR_A", "normal"), ("BRG2", "bearing_OR"), ("ECC2", "ecc_static")]):
        r, d = pick(cond, 100)
        f, a = welch(d.ay_mps2.values)
        ax.semilogy(f, a, color=C[lab], lw=1.4)
        fr, fl = r.f_r_Hz, r.f_line_Hz
        marks = [(fr, "f_r", "k")]
        marks.append((2 * fl, "2f_line", "gray"))
        if lab == "bearing_OR":
            marks += [(r.BPFO_Hz, "BPFO", "#d62728"), (2 * r.BPFO_Hz, "2 BPFO", "#d62728")]
        if lab == "ecc_static":
            marks += [(2 * fl - fr, "2f_line - f_r", "#2ca02c"), (2 * fl + fr, "2f_line + f_r", "#2ca02c")]
        for i, (x, sl, c) in enumerate(marks):
            ax.axvline(x, color=c, ls="--", lw=1, alpha=0.8)
            ax.text(x + 1.5, 1.2, sl, rotation=90, va="top", ha="left", fontsize=11, color=c)
        ax.set_ylim(1e-4, 2)
        ax.set_xlim(0, 250)
        ax.set_ylabel("ASD (m/s$^2$/$\\sqrt{Hz}$)")
        ax.set_title(f"{NAME[lab]}  |  100 % load  |  rpm = {r.rpm_sim:.0f}", loc="left")
    axs[-1].set_xlabel("Frequency (Hz)")
    tag(fig)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "fig03_spectra.png"), bbox_inches="tight")
    plt.close(fig)


# ---------------------------------------------------------------- 4 spectrogram-like envelope spectra
def fig_envelope():
    from scipy import signal
    fig, axs = plt.subplots(1, 2, figsize=(14, 5.5), sharey=True)
    for ax, cond in zip(axs, ["NOR_A", "BRG2"]):
        r, d = pick(cond, 100)
        x = d.ay_mps2.values - d.ay_mps2.mean()
        b, a = signal.butter(4, 100 / 500, "high")
        env = np.abs(signal.hilbert(signal.filtfilt(b, a, x)))
        f, p = welch(env, nper=4096)
        ax.plot(f, p, color=C[r.fault_label], lw=1.4)
        ax.axvline(r.BPFO_Hz, color="k", ls="--"); ax.text(r.BPFO_Hz + 1, ax.get_ylim()[1] * 0.9, "BPFO", fontsize=12)
        ax.set_xlim(0, 160); ax.set_xlabel("Frequency (Hz)")
        ax.set_title(NAME[r.fault_label])
    axs[0].set_ylabel("Envelope spectrum (m/s$^2$/$\\sqrt{Hz}$)")
    tag(fig); fig.tight_layout()
    fig.savefig(os.path.join(FIG, "fig04_envelope_spectrum.png"), bbox_inches="tight")
    plt.close(fig)


# ---------------------------------------------------------------- 5 3-D waterfall
def fig_waterfall():
    fig = plt.figure(figsize=(13, 8))
    ax = fig.add_subplot(111, projection="3d")
    conds = [("NOR_A", "normal"), ("BRG1", "bearing_OR"), ("BRG2", "bearing_OR"),
             ("ECC1", "ecc_static"), ("ECC2", "ecc_static")]
    labels = ["Normal", "Bearing 0.5 mm", "Bearing 1.0 mm", "Ecc. 0.05 mm", "Ecc. 0.10 mm"]
    for i, ((cond, lab), name) in enumerate(zip(conds, labels)):
        r, d = pick(cond, 100)
        f, a = welch(d.ay_mps2.values)
        m = f <= 200
        ax.plot(f[m], np.full(m.sum(), i), a[m] * 1, color=C[lab], lw=1.6)
        ax.add_collection3d(Poly3DCollection(
            [list(zip(f[m], np.full(m.sum(), i), a[m])) + [(f[m][-1], i, 0), (f[m][0], i, 0)]],
            facecolor=C[lab], alpha=0.18))
    ax.set_xlabel("Frequency (Hz)", labelpad=12)
    ax.set_zlabel("ASD (m/s$^2$/$\\sqrt{Hz}$)", labelpad=10)
    ax.set_yticks(range(5)); ax.set_yticklabels(labels, fontsize=11)
    ax.set_zlim(0, 0.7)
    ax.tick_params(axis='y', pad=6)
    ax.view_init(elev=28, azim=-62)
    ax.set_title("3-D spectra by condition (100 % load)", pad=14)
    tag(fig)
    fig.savefig(os.path.join(FIG, "fig05_3d_waterfall_conditions.png"), bbox_inches="tight")
    plt.close(fig)


# ---------------------------------------------------------------- 6 3-D spectra vs load
def fig_load():
    fig = plt.figure(figsize=(13, 8))
    ax = fig.add_subplot(111, projection="3d")
    for i, load in enumerate([0, 50, 100]):
        r, d = pick("ECC2", load)
        f, a = welch(d.ay_mps2.values)
        m = (f >= 60) & (f <= 140)
        ax.plot(f[m], np.full(m.sum(), load), a[m], color=plt.cm.viridis(i / 2), lw=2)
    ax.set_xlabel("Frequency (Hz)", labelpad=12); ax.set_ylabel("Load (%)", labelpad=12)
    ax.set_zlabel("ASD (m/s$^2$/$\\sqrt{Hz}$)", labelpad=10)
    ax.view_init(elev=26, azim=-60)
    ax.set_title("Static eccentricity (0.10 mm): sidebands move with speed as load rises", pad=14)
    tag(fig)
    fig.savefig(os.path.join(FIG, "fig06_3d_ecc_vs_load.png"), bbox_inches="tight")
    plt.close(fig)


# ---------------------------------------------------------------- 7 3-D motor + sensor mount
def _cyl(ax, x0, x1, rad, col, n=40, alpha=0.9):
    th = np.linspace(0, 2 * np.pi, n)
    X = np.array([[x0] * n, [x1] * n])
    Y = np.array([rad * np.cos(th)] * 2)
    Z = np.array([rad * np.sin(th)] * 2)
    ax.plot_surface(X, Y, Z, color=col, alpha=alpha, linewidth=0, shade=True)
    for x in (x0, x1):
        ax.plot_surface(np.full((2, n), x), np.outer([0, 1], rad * np.cos(th)),
                        np.outer([0, 1], rad * np.sin(th)), color=col, alpha=alpha, linewidth=0)


def fig_motor3d():
    fig = plt.figure(figsize=(13, 8))
    ax = fig.add_subplot(111, projection="3d")
    _cyl(ax, 0, 200, 80, "#8fa8c8")        # stator housing (mm)
    _cyl(ax, 200, 215, 85, "#5d7aa3")      # drive-end shield
    _cyl(ax, -15, 0, 85, "#5d7aa3")        # non-drive-end shield
    _cyl(ax, 215, 275, 9.5, "#444444")     # 19 mm shaft
    # feet / base plate
    xs, ys = np.meshgrid([-20, 230], [-120, 120])
    ax.plot_surface(xs, ys, np.full_like(xs, -95, dtype=float), color="#999999", alpha=0.8)
    # sensor board on DE shield (50 mm round PCB, normal toward +z)
    th = np.linspace(0, 2 * np.pi, 60)
    cx, cy, cz = 207, 0, 85
    px = cx + 40 * np.cos(th); py = cy + 40 * np.sin(th)
    ax.plot_trisurf(px, py, np.full_like(px, cz + 3), color="#2e7d32", alpha=0.95)
    # axes of the sensor
    L = 70
    for vec, col, name, off in [((1, 0, 0), "red", "x: axial", (8, 0, 0)),
                                ((0, 1, 0), "blue", "y: radial horizontal", (0, 8, 0)),
                                ((0, 0, 1), "green", "z: radial vertical", (0, 0, 8))]:
        ax.quiver(cx, cy, cz + 3, *(L * np.array(vec)), color=col, lw=3.5, arrow_length_ratio=0.18)
        ax.text(cx + L * vec[0] + off[0], cy + L * vec[1] + off[1], cz + 3 + L * vec[2] + off[2], name,
                color=col, fontsize=14, weight="bold")
    fig.text(0.5, 0.04, "Green disc = MPU-6050 + ESP32 board, bolted to the drive-end shield near the bearing "
             "(enlarged for clarity).\nDark cylinder = 19 mm shaft; grey plate = base plate.", ha="center", fontsize=13, color="#1b5e20")
    ax.set_xlabel("axial x (mm)"); ax.set_ylabel("y (mm)"); ax.set_zlabel("z (mm)")
    ax.set_box_aspect((3.2, 2, 2))
    ax.set_xlim(-30, 300); ax.set_ylim(-130, 130); ax.set_zlim(-100, 180)
    ax.view_init(elev=22, azim=-55)
    ax.set_title("Sensor mounting and axis definition (schematic, not to scale)", pad=14)
    fig.savefig(os.path.join(FIG, "fig07_3d_motor_sensor.png"), bbox_inches="tight")
    plt.close(fig)


# ---------------------------------------------------------------- 8 3-D feature space
def fig_feature3d():
    F = pd.read_csv(os.path.join(RES, "features_SIM.csv"))
    fig = plt.figure(figsize=(12, 8.5))
    ax = fig.add_subplot(111, projection="3d")
    for lab, g in F.groupby("label"):
        ax.scatter(g["ay_env_BPFO"], g["ay_A_sb_high"], g["ay_rms"], s=70, color=C[lab],
                   label=NAME[lab], edgecolor="k", lw=0.5)
    ax.set_xlabel("Envelope line at BPFO", labelpad=10)
    ax.set_ylabel("Amp. at 2f_line + f_r", labelpad=10)
    ax.set_zlabel("RMS (m/s$^2$)", labelpad=10)
    ax.legend(loc="upper left")
    ax.view_init(elev=22, azim=-50)
    ax.set_title("Feature space, 54 simulated runs", pad=14)
    tag(fig)
    fig.savefig(os.path.join(FIG, "fig08_3d_feature_space.png"), bbox_inches="tight")
    plt.close(fig)


# ---------------------------------------------------------------- 9 confusion + importance
def fig_results():
    cm = pd.read_csv(os.path.join(RES, "confusion_SIM.csv"), index_col=0)
    imp = pd.read_csv(os.path.join(RES, "feature_importance_SIM.csv"), index_col=0).iloc[:, 0]
    fig, axs = plt.subplots(1, 2, figsize=(15, 6))
    ax = axs[0]
    ax.imshow(cm.values, cmap="Blues"); ax.grid(False)
    short = ["Normal", "Bearing", "Eccentr."]
    ax.set_xticks(range(3)); ax.set_xticklabels(short); ax.set_yticks(range(3)); ax.set_yticklabels(short)
    for i in range(3):
        for j in range(3):
            ax.text(j, i, int(cm.values[i, j]), ha="center", va="center", fontsize=20,
                    color="white" if cm.values[i, j] > cm.values.max() / 2 else "black")
    ax.set_xlabel("Predicted"); ax.set_ylabel("True")
    ax.set_title("Confusion matrix (repeat 3 held out)")
    axs[1].barh(imp.index[::-1], imp.values[::-1], color="#4c78a8")
    axs[1].set_xlabel("Random-forest importance"); axs[1].set_title("Top features")
    tag(fig); fig.tight_layout()
    fig.savefig(os.path.join(FIG, "fig09_classifier_results.png"), bbox_inches="tight")
    plt.close(fig)


# ---------------------------------------------------------------- 10 calibration (6 positions)
def fig_flowchart():
    fig, ax = plt.subplots(figsize=(8, 12))
    ax.set_xlim(0, 8); ax.set_ylim(0, 12); ax.axis("off"); ax.grid(False)
    steps = ["Static calibration\n(6 positions, 10 s each)", "Fit bearings / set fault\n(measure and photograph)",
             "Warm up 10 min at chosen load", "Measure rpm + housing temperature",
             "Log 5 min @ 1 kHz (raw CSV)", "Measure temperature again,\nfill metadata row",
             "Remount sensor, repeat x3", "Daily checks:\nrate, gravity, 16-bit steps, clipping, spectra"]
    for i, s in enumerate(steps):
        y = 11 - i * 1.45
        ax.add_patch(FancyBboxPatch((1.2, y - 0.5), 5.6, 1.0, boxstyle="round,pad=0.05", fc="#e8f1fb", ec="k", lw=1.4))
        ax.text(4, y, s, ha="center", va="center", fontsize=14)
        if i < len(steps) - 1:
            ax.add_patch(FancyArrowPatch((4, y - 0.55), (4, y - 0.95), arrowstyle="-|>", mutation_scale=20, lw=2))
    ax.set_title("Procedure for every run", fontsize=17, weight="bold")
    fig.savefig(os.path.join(FIG, "fig10_procedure_flow.png"), bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    for fn in (fig_block, fig_time, fig_spectra, fig_envelope, fig_waterfall, fig_load,
               fig_motor3d, fig_feature3d, fig_results, fig_flowchart):
        fn(); print("ok", fn.__name__)
