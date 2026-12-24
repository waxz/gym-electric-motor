"""Figures: our simulator against real motor datasheets, and against a real drive's measurements.
  figures/datasheets_vs_simulator.png: five commercial motors, output torque vs output speed. Blue: steady torque of
      motorsim's full FOC drive (dq motor, SVPWM limit, current limit) at held speeds, with parameters taken from the
      datasheet (the C++ core in the GEM fork reproduces motorsim to 1e-12). Orange: the datasheet's own points.
  figures/tytan_measured_vs_datasheet.png: PACE's Tytan hip drive, 15 recordings at 10 kHz: measured operating points
      against the datasheet's torque-speed line and the physics envelope from the parameters fitted in ch19.
Needs matplotlib (run with GEM_PYTHON); the Tytan figure needs data/pace/single_drive/trajectories.npy."""
import math
import os

import numpy as np

from common import check, done, header

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    print("skipped: matplotlib is not installed (set GEM_PYTHON)"); raise SystemExit(0)
from dataclasses import replace

from datasheets import SHEETS
from motorsim import PMSM, Drive, FOCDrive, foc_envelope_clip

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "figures")
os.makedirs(OUT, exist_ok=True)
RPM = 2 * math.pi / 60
BLUE, ORANGE = "#257de0", "#f47230"            # categorical slots 1 and 2 (validated: CVD dE 26.6)
INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": AXIS, "axes.labelcolor": INK2, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.titlecolor": INK, "axes.grid": True, "grid.color": GRID,
                     "grid.linewidth": 0.6, "axes.spines.top": False, "axes.spines.right": False,
                     "legend.frameon": False, "legend.labelcolor": INK2})


def sim_model(d):
    """Datasheet -> motorsim parameters: Ke from Kv (line-to-line peak), phase R, L = pp / 2 (or R as printed)."""
    ke = 60 / (2 * math.pi * d["Kv"])
    R = d["R_pp"] / 2 if "R_pp" in d else d["R"]
    L = d["L_pp"] / 2
    m = PMSM(p=d["p"], Rs=R, Ld=L, Lq=L, psi=ke / (math.sqrt(3) * d["p"]), Jr=d["J"])
    I = d.get("I_peak", d.get("I_stall"))
    return m, Drive(Vdc=d["V"], Imax=I if I else 1e3, N=d["N"]), I


def steady_torque(m, drv, w_out, settle=0.03):
    """Full FOC drive at a held output speed, maximum torque request, torque after `settle` seconds."""
    fd = FOCDrive(m, drv, np.float64(0.0))
    tau = 0.0
    for _ in range(int(settle * 1000)):
        tau = float(fd.step(np.float64(1e9), np.float64(w_out), 1e-3))
    return tau


header("figure 1: datasheets vs simulator")
names = [k for k, d in SHEETS.items() if "Kv" in d and "p" in d]
fig, axes = plt.subplots(2, 3, figsize=(11, 6.6))
nl_err = {}
for ax, name in zip(axes.flat, names):
    d = SHEETS[name]
    m, drv, I = sim_model(d)
    n0_sheet = d["n0"]
    speeds = np.linspace(0, 1.08 * d["Kv"] * d["V"] / d["N"], 40)
    tq = np.array([steady_torque(m, drv, n * RPM) for n in speeds])
    k = int(np.argmax(tq <= 1e-3)) if (tq <= 1e-3).any() else 0
    zero = np.interp(0.0, [tq[k], tq[k - 1]], [speeds[k], speeds[k - 1]]) if k > 0 else np.nan  # crossing
    nl_err[name] = zero / n0_sheet - 1
    ax.plot(speeds, tq, color=BLUE, lw=2, label="simulator (FOC, datasheet parameters)")
    pts = [(n0_sheet, 0.0, "D", "no-load"), (d["n_nom"], d["T_nom"], "o", "nominal")]
    if "T_peak" in d:
        pts.append((0.0, d["T_peak"], "^", "peak"))
    if "T_stall" in d:
        pts.append((0.0, d["T_stall"], "^", "stall"))
        # maxon's own line: no-load speed and speed/torque gradient (= R / Kt^2)
        g = d["R_pp"] / d["Kt"] ** 2 / RPM                   # rpm per N m
        tt = np.linspace(0, d["T_stall"], 50)
        ax.plot(n0_sheet - g * tt, tt, color=ORANGE, lw=1.2, ls="--", label="datasheet speed-torque line")
    for x, y, mk, lab in pts:
        ax.plot([x], [y], mk, color=ORANGE, ms=8, mec="white", mew=1.2, zorder=5)
        ax.annotate(lab, (x, y), textcoords="offset points", xytext=(6, 5), color=INK2, fontsize=8)
    ttl = (f"{d['V']:.0f} V, Kv {d['Kv']} rpm/V, {d['p']} pole pairs, " +
           (f"{I:.0f} A limit" if I else "no peak current published"))
    ax.set_title(f"{name}\n", fontsize=10, loc="left")
    ax.text(0.0, 1.02, ttl, transform=ax.transAxes, ha="left", va="bottom", color=INK2, fontsize=7.5)
    ax.set_xlabel("output speed (rpm)")
    ax.set_ylabel("output torque (N m)")
    ax.set_xlim(0, speeds[-1] * 1.04)
    if I:
        ax.set_ylim(0, 1.15 * max(tq.max(), max(y for _, y, _, _ in pts)))
    else:                                         # voltage limit only: 126 N m at standstill would hide the points
        ymax = 3 * d["T_nom"]
        ax.set_ylim(0, ymax)
        ax.text(0.03, 0.96, f"simulator rises to {tq[0]:.0f} N m at standstill\n(voltage limit only)",
                transform=ax.transAxes, va="top", color=INK2, fontsize=7.5)
    print(f"  {name:26}: simulated no-load {zero:6.0f} rpm, sheet {n0_sheet} rpm")
ax = axes.flat[len(names)]
ax.axis("off")
h, l = axes.flat[0].get_legend_handles_labels()
from matplotlib.lines import Line2D  # noqa: E402
h += [Line2D([], [], ls="", marker=mk, color=ORANGE, ms=8, mec="white") for mk in ("D", "o", "^")]
l += ["datasheet: no-load speed", "datasheet: nominal point", "datasheet: peak / stall torque"]
ax.legend(h, l, loc="upper left", fontsize=8.5)
ax.text(0.0, 0.0, "Simulator: motorsim FOC drive, steady torque\nat a held speed; SVPWM limit Vdc/sqrt(3); psi from\n"
        "Kv as line-to-line peak; phase R, L = pp / 2.\nmaxon: the simulated plateau is lower than the\nstall torque "
        "because maxon's Kt is per DC amp\n(Kt = Ke), ours per peak phase amp (0.866 Ke).", transform=ax.transAxes,
        color=INK2, fontsize=7.5, va="bottom")
fig.suptitle("Commercial motors: datasheet values vs our simulator", x=0.01, ha="left", fontsize=12, color=INK)
fig.tight_layout()
p1 = os.path.join(OUT, "datasheets_vs_simulator.png")
fig.savefig(p1, dpi=150)
plt.close(fig)
print(f"  wrote {os.path.relpath(p1)}")
check("simulated no-load speeds within 2 % of the datasheets", all(abs(e) < 0.02 for e in nl_err.values()))

header("figure 2: Tytan drive, measured vs datasheet")
from paths import data_path  # noqa: E402
path = data_path("pace/single_drive/trajectories.npy")
if not os.path.exists(path):
    print("  skipped: data/pace/single_drive/trajectories.npy not found")
else:
    tr = np.load(path, allow_pickle=True).item()
    W, T = [], []
    KT, P, R, L, PSI = 0.563, 13, 0.533, 0.387e-3, 28.85e-3          # fitted in ch19_real_drive.py
    for load in tr:
        for gains in tr[load]:
            x = tr[load][gains]
            W.append(np.asarray(x["motor_vel"], float)[::20])
            T.append(KT * np.asarray(x["current_q"], float)[::20])
    W, T = np.concatenate(W), np.concatenate(T)
    sign = np.sign(np.polyfit(W[np.abs(T) > 5], T[np.abs(T) > 5], 1)[0]) or 1.0
    fig, ax = plt.subplots(figsize=(7.6, 6.0))
    hb = ax.hexbin(W, T, gridsize=70, bins="log", cmap="Greys", mincnt=1, linewidths=0)
    ws = np.linspace(-100, 100, 801)
    lin_top = np.minimum(27 * (1 - ws / 94), 25)
    lin_bot = np.maximum(-27 * (1 + ws / 94), -25)
    ax.plot(ws, lin_top, color=ORANGE, lw=2, label="datasheet limits (PACE: 27 N m, 94 rad/s, 25 N m cap)")
    ax.plot(ws, lin_bot, color=ORANGE, lw=2)
    mot = PMSM(p=P, Rs=R, Ld=L, Lq=L, psi=PSI, Jr=1e-4)
    for vbus, ls, lab in ((48.4, "-", "physics envelope, bus 48.4 V (fitted R, L, psi)"),
                          (40.7, ":", "physics envelope, bus sagged to 40.7 V")):
        dr = Drive(Vdc=vbus, Imax=25 / KT, N=1.0)
        top = np.array([float(foc_envelope_clip(1e9, np.float64(w), mot, dr)) for w in ws])
        bot = np.array([float(foc_envelope_clip(-1e9, np.float64(w), mot, dr)) for w in ws])
        we = P * ws                                   # no steady state where the voltage circle cannot be met
        disc = (R * we * PSI) ** 2 - ((we * L) ** 2 + R ** 2) * ((we * PSI) ** 2 - dr.Vmax ** 2)
        top[disc < 0] = np.nan
        bot[disc < 0] = np.nan
        ax.plot(ws, top, color=BLUE, lw=2, ls=ls, label=lab)
        ax.plot(ws, bot, color=BLUE, lw=2, ls=ls)
    ax.axhline(0, color=AXIS, lw=0.8)
    ax.axvline(0, color=AXIS, lw=0.8)
    ax.set_xlim(-100, 100)
    ax.set_ylim(-32, 32)
    ax.set_xlabel("motor speed (rad/s)")
    ax.set_ylabel("motor torque = k_t i_q (N m)")
    ax.set_title("Tytan hip drive: 15 recordings vs datasheet and physics", loc="left", fontsize=11)
    ax.plot([74.5], [0], "o", color=BLUE, ms=7, mec="white", zorder=5)
    ax.plot([94], [0], "D", color=ORANGE, ms=7, mec="white", zorder=5)
    ax.text(97, 17, "no-load speed\ndatasheet 94 rad/s\nphysics 74.5 rad/s\nmeasured max 71.4 rad/s",
            ha="right", va="center", color=INK2, fontsize=8)
    cb = fig.colorbar(hb, ax=ax, pad=0.01)
    cb.set_label("samples (log)", color=INK2)
    fig.legend(*ax.get_legend_handles_labels(), loc="lower center", ncol=2, fontsize=8)
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    p2 = os.path.join(OUT, "tytan_measured_vs_datasheet.png")
    fig.savefig(p2, dpi=150)
    plt.close(fig)
    top_ = np.array([float(foc_envelope_clip(1e9, np.float64(w), mot, Drive(Vdc=48.4, Imax=25 / KT, N=1.0)))
                     for w in np.abs(W)])
    out = np.mean(np.abs(T) > top_ * 1.05 + 0.5)
    print(f"  {len(W)} samples (every 20th); {out*100:.2f} % lie outside the 48.4 V physics envelope (+5 %, +0.5 N m)")
    print(f"  wrote {os.path.relpath(p2)}")
    check("measured points lie inside the physics envelope (< 1 % outside)", out < 0.01)
done()
