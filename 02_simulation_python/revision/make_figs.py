"""Revised Fig. 11 and new Fig. 12 for the EiE revision (same size/style as the submitted figures)."""
import numpy as np, pandas as pd
import matplotlib
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]

matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

R = str(ROOT / '03_revision_results') + '/'
OUT = str(ROOT / '03_revision_results' / 'figures') + '/'
import os; os.makedirs(OUT, exist_ok=True)
plt.rcParams.update({'font.family': 'Liberation Serif', 'font.size': 7.5, 'axes.linewidth': 0.6,
                     'xtick.major.width': 0.6, 'ytick.major.width': 0.6, 'xtick.major.size': 2.5,
                     'ytick.major.size': 2.5, 'mathtext.fontset': 'stix', 'pdf.fonttype': 42})
BLK = '#222222'; BLU = '#4aa3df'
W, H = 243.792 / 72, 152.64 / 72

def thr(sub, col, t=0.95):
    g = sub.groupby('amp')[col].mean(); a, v = g.index.values, g.values
    for i in range(len(a)):
        if np.all(v[i:] >= t):
            return a[i], i == 0
    return np.nan, False

# ---------------- Fig. 11 (revised) ----------------
E = pd.read_csv(R + 'E_bearing_nominal.csv'); D = pd.read_csv(R + 'D_ecc_nominal.csv'); A = pd.read_csv(R + 'A_auc_vs_fn.csv')
fig = plt.figure(figsize=(W, H * 1.18))
gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.05], wspace=0.55, hspace=0.25, left=0.19, right=0.98, top=0.80, bottom=0.22)
axa = fig.add_subplot(gs[:, 0])
cats = [('D1', 'D1'), ('D2', 'D2'), ('E1d', 'E1 dyn.'), ('E2d', 'E2 dyn.'), ('E1s', 'E1 stat.'), ('E2s', 'E2 stat.')]
def vals(mount, key):
    if key in ('D1', 'D2'):
        s = E[(E.mount == mount) & (E.fault == key)]; return s.Lo, s.Ro
    eps = 16.7 if key[1] == '1' else 33.3; model = 'dynamic' if key[2] == 'd' else 'static'
    s = D[(D.mount == mount) & (D.model == model) & (D.eps == eps)]; return s.L2, s.Rs
y = 0; yt = []; yl = []
for mount, mlab in (('stiff', 'Stiff'), ('compliant', 'Compliant')):
    y0 = y
    for key, lab in cats:
        a, r = vals(mount, key)
        for off, v, c, hatch in ((-0.19, a, BLK, None), (0.19, r, BLU, None)):
            axa.barh(y + off, v.mean() - 0.5, left=0.5, height=0.36, color=c, edgecolor='white', linewidth=0.3)
            axa.errorbar(v.mean(), y + off, xerr=[[v.mean() - v.min()], [v.max() - v.mean()]], fmt='none', ecolor='#888888', elinewidth=0.6, capsize=1.2)
        yt.append(y); yl.append(lab); y += 1
    axa.text(-0.5, (y0 + y - 1) / 2, mlab, rotation=90, va='center', ha='center', transform=axa.get_yaxis_transform())
    y += 0.6
axa.set_yticks(yt); axa.set_yticklabels(yl, fontsize=6.8); axa.invert_yaxis()
axa.set_xlim(0.38, 1.0); axa.set_xticks([0.5, 0.75, 1.0]); axa.set_xticklabels(['0.5', '0.75', '1'])
axa.axvline(0.5, color='#999999', lw=0.6, ls=':', zorder=0)
axa.text(0.5, 1.005, 'chance', transform=axa.get_xaxis_transform(), ha='center', va='bottom', fontsize=6.0, color='#555555')
axa.set_xlabel('Area under ROC curve'); axa.tick_params(axis='y', length=0)
axa.text(0.5, -0.3, '(a)', transform=axa.transAxes, ha='center', fontsize=8)
for k, (key, lab) in enumerate((('D1', 'D1'), ('D2', 'D2'))):
    ax = fig.add_subplot(gs[k, 1])
    g = A.groupby('fn')
    for col, c, ls, mk in ((key + '_Lo', BLK, '-', 'o'), (key + '_Ro', BLU, '--', '^')):
        m = g[col].mean(); lo = g[col].min(); hi = g[col].max()
        ax.errorbar(m.index, m.values, yerr=[m.values - lo.values, hi.values - m.values], color=c, ls=ls, marker=mk,
                    ms=2.6, lw=0.9, elinewidth=0.5, capsize=1.2, mfc=c if mk == 'o' else 'white')
    for fx, t in ((100, r'$2f_l$'), (200, r'$4f_l$')):
        ax.axvline(fx, color='#999999', lw=0.5, ls=':')
        if k == 0: ax.text(fx * 1.04, 1.02, t, ha='left', va='bottom', fontsize=6.5, transform=ax.get_xaxis_transform(), clip_on=False)
    ax.axhline(0.5, color='#999999', lw=0.5, ls=':')
    ax.set_xscale('log'); ax.set_xlim(55, 440); ax.set_ylim(0.33, 1.05)
    ax.set_xticks([60, 100, 200, 400]); ax.set_xticklabels(['60', '100', '200', '400'] if k == 1 else [])
    ax.xaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    ax.set_yticks([0.4, 0.7, 1.0]); ax.text(0.95, 0.08, lab, transform=ax.transAxes, ha='right', fontsize=7.5)
    ax.grid(alpha=0.25, lw=0.4)
    if k == 1:
        ax.set_xlabel('Natural frequency (Hz)')
        ax.text(0.5, -0.7, '(b)', transform=ax.transAxes, ha='center', fontsize=8)
fig.text(0.555, 0.5, 'Area under ROC curve', rotation=90, va='center', ha='center')
from matplotlib.legend_handler import HandlerTuple
fig.legend(handles=[(Patch(color=BLK), Line2D([], [], color=BLK, marker='o', ms=2.6, lw=0.9)), (Patch(color=BLU), Line2D([], [], color=BLU, ls='--', marker='^', ms=2.6, mfc='white', lw=0.9))],
           labels=['amplitude indicator', 'ratio indicator'], ncol=2, loc='upper center', frameon=False,
           handler_map={tuple: HandlerTuple(ndivide=None, pad=0.6)}, handlelength=2.6, columnspacing=1.2, handletextpad=0.4, bbox_to_anchor=(0.55, 1.0))
fig.savefig(OUT + 'fig11_rev.pdf'); fig.savefig(OUT + 'fig11_rev.png', dpi=600)

# ---------------- Fig. 12 (new): minimum detectable amplitude ----------------
B = pd.read_csv(R + 'B_min_detectable.csv'); B2 = pd.read_csv(R + 'B2_static_known_load.csv')
fig, (a1, a2) = plt.subplots(1, 2, figsize=(W, H * 1.08), gridspec_kw=dict(wspace=0.55, left=0.13, right=0.98, top=0.97, bottom=0.26))
fns = sorted(B.fn.unique())
def series(sub, col):
    xs, ys, op = [], [], []
    for fn in fns:
        a, at_floor = thr(sub[sub.fn == fn], col)
        xs.append(fn); ys.append(a); op.append(at_floor)
    return np.array(xs), np.array(ys), np.array(op)
x, yl, f = series(B[B.fault == 'bearing'], 'Lo'); a1.plot(x, yl * 1e3, '-o', color=BLK, ms=2.8, lw=0.9)
x, yr, f2 = series(B[B.fault == 'bearing'], 'Ro'); a1.plot(x, yr * 1e3, '--^', color=BLU, ms=2.8, lw=0.9, mfc='white')
for J, t in ((4, 'D1'), (10, 'D2')):
    a1.axhline(J, color='#999999', lw=0.5, ls=':'); a1.text(9, J * (1.12 if t == 'D2' else 0.9), t, fontsize=6.3, va='bottom' if t == 'D2' else 'top', ha='left')
for i in np.where(f)[0]: a1.annotate('', xy=(x[i], yl[i] * 1e3 * 0.75), xytext=(x[i], yl[i] * 1e3), arrowprops=dict(arrowstyle='->', lw=0.5, color=BLK))
a1.set_yscale('log'); a1.set_ylim(0.15, 50); a1.set_ylabel(r'Minimum detectable $J$ (mN$\cdot$s)')
x, yd, fd = series(B[B.fault == 'ecc_dynamic'], 'Ls'); a2.plot(x, yd, '-s', color=BLU, ms=2.6, lw=0.9, mfc='white')
x, ys, fs_ = series(B[B.fault == 'ecc_static'], 'L2'); a2.plot(x, ys, '-o', color=BLK, ms=2.8, lw=0.9)
for fn in (10., 150.):
    s = B2[B2.fn == fn]; v = max(thr(ss, 'L2')[0] for _, ss in s.groupby('load'))
    a2.plot([fn], [v], 'D', color=BLK, ms=3.0, mfc='white')
for i in np.where(fd)[0]: a2.annotate('', xy=(x[i], yd[i] * 0.72), xytext=(x[i], yd[i]), arrowprops=dict(arrowstyle='->', lw=0.5, color=BLU))
a2.axhline(0.10, color='#999999', lw=0.5, ls=':'); a2.text(9, 0.112, r'assumed $\kappa_e$', fontsize=6.0, va='bottom', ha='left')
a2.set_yscale('log'); a2.set_ylim(0.0015, 5.0); a2.set_ylabel(r'Minimum detectable $\kappa_e$ (N per %)')
for ax, t in ((a1, '(a)'), (a2, '(b)')):
    ax.set_xscale('log'); ax.set_xlim(8, 440); ax.set_xticks([10, 30, 100, 400]); ax.set_xticklabels(['10', '30', '100', '400'])
    ax.xaxis.set_minor_formatter(matplotlib.ticker.NullFormatter()); ax.grid(alpha=0.25, lw=0.4, which='both')
    ax.set_xlabel('Natural frequency (Hz)'); ax.text(0.5, -0.36, t, transform=ax.transAxes, ha='center', fontsize=8)
a1.legend([Line2D([], [], color=BLK, marker='o', ms=2.8, lw=0.9), Line2D([], [], color=BLU, ls='--', marker='^', ms=2.8, mfc='white', lw=0.9)],
           [r'$L_o$', r'$R_o$'], loc='lower right', frameon=False, fontsize=6.6, handlelength=1.8)
a2.legend([Line2D([], [], color=BLU, marker='s', ms=2.6, mfc='white', lw=0.9), Line2D([], [], color=BLK, marker='o', ms=2.8, lw=0.9),
           Line2D([], [], color=BLK, marker='D', ms=3, mfc='white', lw=0)],
          [r'dynamic: $L_s$, $R_s$', r'static: $L_2$', r'static: $L_2$, load known'], loc='upper right', frameon=False, fontsize=6.2, handlelength=1.8, borderaxespad=0.2)
fig.savefig(OUT + 'fig12_rev.pdf'); fig.savefig(OUT + 'fig12_rev.png', dpi=600)
print('ok')
