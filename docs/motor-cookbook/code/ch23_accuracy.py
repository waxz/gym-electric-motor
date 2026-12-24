"""Chapter 23: how accurate is our FOC simulator against real motors? Baselines with measurements:
  (1) T-motor U8Lite KV100 dyno map (Hsieh, Yeon, Herr 2023, github.com/thhsieh/U8-Kv100-Dyno-Data): torque at
      held speed x current setpoint, 24 V and 36 V. Models fitted on 24 V, tested on 36 V.
  (2) PACE's Tytan hip drive: the 1-1250 Hz current-loop chirp (closed-loop frequency response).
Needs data/u8_kv100_dyno/ and data/pace/single_drive/; matplotlib for the figures (GEM_PYTHON)."""
import os

import numpy as np
from scipy.optimize import least_squares
from scipy.signal import csd, welch

from common import check, done, header

HERE = os.path.dirname(os.path.abspath(__file__))
from paths import data_path  # noqa: E402
U8 = data_path("u8_kv100_dyno")
TY = data_path("pace/single_drive/current_trajectory_1250_hz.npy")
try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    plt = None
BLUE, ORANGE, INK, INK2, GRID, AXIS = "#257de0", "#f47230", "#191919", "#666666", "#e7e7e7", "#c2c2c2"
if plt:
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": AXIS, "axes.labelcolor": INK2, "xtick.color": INK2,
                         "ytick.color": INK2, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
                         "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False,
                         "legend.labelcolor": INK2})
FIG = os.path.join(HERE, "..", "figures")

# ---------------------------------------------------------------------------------------------------------------
header("1. U8Lite KV100 dyno map: datasheet-only model vs fitted models (fit 24 V, test 36 V)")
if not os.path.isdir(U8):
    print("  skipped: data/u8_kv100_dyno not found"); res_u8 = None
else:
    def load(V):
        rpm = np.loadtxt(f"{U8}/avg_rpm{V}.csv", delimiter=",")
        T = np.loadtxt(f"{U8}/avg_trqNm{V}.csv", delimiter=",")
        I = np.loadtxt(f"{U8}/curr_setpoints{V}.csv", delimiter=",")
        m = (rpm > 50) & (I > 0)
        return dict(w=rpm[m] * 2 * np.pi / 60, I=I[m], T=T[m], V=float(V), rpm=rpm, Tg=T, Ig=I)
    d24, d36 = load(24), load(36)
    p, Rph, Lph = 21, 0.186 / 2, 138e-6 / 2      # pole pairs (paper); R, L: Lee et al. U8-KV100 terminal values / 2
    KE_DS = 60 / (2 * np.pi * 100) / np.sqrt(3)  # datasheet Kv 100 as line-to-line peak -> p psi

    def predict(th, w, I, V, kind):
        """kind 0: datasheet (kt = 1.5 p psi from Kv, ideal FOC, SVPWM voltage limit);
        1: + fitted kt, viscous drag; 2: + current-vector lag we*Td (a surrogate for the drive)."""
        kt, b, Td = th
        we = p * w
        psi = KE_DS / p if kind == 0 else kt / (1.5 * p)
        iq = I * np.cos(we * Td) if kind == 2 else I
        vmax = V / np.sqrt(3)
        a = (we * Lph) ** 2 + Rph ** 2
        bb = Rph * we * psi
        c = (we * psi) ** 2 - vmax ** 2
        iq_lim = (-bb + np.sqrt(np.clip(bb * bb - a * c, 0, None))) / a
        tq = 1.5 * p * psi * np.minimum(iq, iq_lim)
        return np.maximum(tq - (b * w if kind >= 1 else 0), 0)

    def rmse(th, d, kind):
        return float(np.sqrt(np.mean((predict(th, d["w"], d["I"], d["V"], kind) - d["T"]) ** 2)))

    res_u8 = {}
    th0 = np.array([1.5 * KE_DS, 0.0, 0.0])
    res_u8[0] = (th0, rmse(th0, d24, 0), rmse(th0, d36, 0))
    for kind, free in ((1, [0, 1]), (2, [0, 1, 2])):
        def r(x):
            th = th0.copy(); th[free] = x
            return predict(th, d24["w"], d24["I"], 24.0, kind) - d24["T"]
        lb, ub = [[0.02, 0, 0][i] for i in free], [[0.3, 0.05, 2e-3][i] for i in free]
        s = least_squares(r, [[0.08, 1e-3, 2e-4][i] for i in free], bounds=(lb, ub), x_scale=[[0.01, 1e-3, 1e-4][i] for i in free])
        th = th0.copy(); th[free] = s.x
        res_u8[kind] = (th, rmse(th, d24, kind), rmse(th, d36, kind))
    # M3: the mechanism measured from the raw logs (ch23_u8_raw.py): kt from the measured flux (2.31 mWb), the drive's
    # current-vector lag 0.39 ms (measured, not fitted); fitted on 24 V: saturation of kt and a speed-dependent loss.
    PSI_MEAS, TD_MEAS = 2.31e-3, 0.39e-3

    def predict3(th, w, I, V):
        alpha, c0, b = th
        we = p * w
        iq = I * np.cos(we * TD_MEAS)
        vmax = V / np.sqrt(3)
        a = (we * Lph) ** 2 + Rph ** 2
        bb = Rph * we * PSI_MEAS
        c = (we * PSI_MEAS) ** 2 - vmax ** 2
        iq_lim = (-bb + np.sqrt(np.clip(bb * bb - a * c, 0, None))) / a
        tq = 1.5 * p * PSI_MEAS * np.minimum(iq, iq_lim) * (1 - alpha * I)
        return np.maximum(tq - c0 * (w > 0) - b * w, 0)

    s3 = least_squares(lambda x: predict3(x, d24["w"], d24["I"], 24.0) - d24["T"], [0.003, 0.01, 1e-3],
                       bounds=([0, 0, 0], [0.02, 0.5, 0.05]), x_scale=[1e-3, 0.01, 1e-3])
    r3 = lambda d: float(np.sqrt(np.mean((predict3(s3.x, d["w"], d["I"], d["V"]) - d["T"]) ** 2)))  # noqa: E731
    res_u8[3] = (np.array([1.5 * p * PSI_MEAS, s3.x[2], TD_MEAS]), r3(d24), r3(d36))
    sig = float(np.sqrt(np.mean(d36["T"] ** 2)))
    names = {0: "M0 datasheet only (Kv, p, R, L; ideal FOC)", 1: "M1 + fitted kt and viscous drag",
             2: "M2 + current-vector lag (fitted surrogate)", 3: "M3 measured lag 0.39 ms + flux; fit loss, sat."}
    for k, (th, e24, e36) in res_u8.items():
        print(f"  {names[k]:44} kt {th[0]:.4f} N m/A, b {th[1]*1e3:5.2f} mN m s, Td {th[2]*1e6:4.0f} us | "
              f"RMSE 24 V {e24:.3f} (fit), 36 V {e36:.3f} N m (held out; {e36/sig*100:.0f} % of RMS torque)")
    w_zero = {}
    for V, d in ((24, d24), (36, d36)):                       # 10 A column: last speed with torque > 0.02 N m
        col = d["Tg"][1:, 4]
        w_zero[V] = d["rpm"][1:, 4][np.where(col > 0.02)[0].max()]
    print(f"  measured (10 A): torque > 0.02 N m up to {w_zero[24]:.0f} rpm at 24 V and {w_zero[36]:.0f} rpm at 36 V; "
          f"Kv 100 x V gives {100*24} and {100*36} rpm (ideal SVPWM FOC)")
    check("the datasheet-only model is wrong by more than the torque itself (RMSE > RMS torque)", res_u8[0][2] > sig)
    check("fitted models reduce the held-out error at least 3x", res_u8[2][2] < res_u8[0][2] / 3)
    print(f"  M3 loss: {s3.x[1]:.3f} N m + {s3.x[2]*1e3:.2f} mN m s/rad x w; saturation alpha {s3.x[0]:.4f} /A")
    print("  held-out (36 V) RMSE by current setpoint:   " + "  ".join(f"{I:>4.0f} A" for I in (2, 5, 10, 20, 30, 40, 50)))
    for k, f in ((2, lambda d: predict(res_u8[2][0], d["w"], d["I"], d["V"], 2)),
                 (3, lambda d: predict3(s3.x, d["w"], d["I"], d["V"]))):
        e = f(d36) - d36["T"]
        row = [np.sqrt(np.mean(e[d36["I"] == I] ** 2)) for I in (2, 5, 10, 20, 30, 40, 50)]
        print(f"    M{k}:{'':38}" + "  ".join(f"{v:6.3f}" for v in row))
    # within the range where the lag was measured (setpoints <= 10 A): fit on 24 V, test on 36 V, M2 refitted too
    lo = lambda d: {k: (v[d["I"] <= 10] if isinstance(v, np.ndarray) and v.shape == d["I"].shape else v)  # noqa: E731
                    for k, v in d.items()}
    l24, l36 = lo(d24), lo(d36)
    s3l = least_squares(lambda x: predict3(x, l24["w"], l24["I"], 24.0) - l24["T"], [0.003, 0.01, 1e-3],
                        bounds=([0, 0, 0], [0.02, 0.5, 0.05]), x_scale=[1e-3, 0.01, 1e-3])
    s2l = least_squares(lambda x: predict(np.r_[x], l24["w"], l24["I"], 24.0, 2) - l24["T"], [0.08, 1e-3, 2e-4],
                        bounds=([0.02, 0, 0], [0.3, 0.05, 2e-3]), x_scale=[0.01, 1e-3, 1e-4])
    e3 = float(np.sqrt(np.mean((predict3(s3l.x, l36["w"], l36["I"], 36.0) - l36["T"]) ** 2)))
    e2 = float(np.sqrt(np.mean((predict(s2l.x, l36["w"], l36["I"], 36.0, 2) - l36["T"]) ** 2)))
    sl = float(np.sqrt(np.mean(l36["T"] ** 2)))
    print(f"  setpoints <= 10 A, fit 24 V, test 36 V: M2 (fitted lag {s2l.x[2]*1e6:.0f} us) {e2:.3f} N m, "
          f"M3 (measured lag 390 us, loss {s3l.x[1]:.3f} + {s3l.x[2]*1e3:.2f} mN m s x w) {e3:.3f} N m "
          f"(RMS torque {sl:.3f})")
    check("within its measured range (<= 10 A) the measured mechanism, with nothing fitted but a loss term, transfers "
          "to 36 V as well as the fitted surrogate (within 5 %) and within 15 % of RMS torque",
          e3 <= 1.05 * e2 and e3 < 0.15 * sl)
    check("above 10 A neither model is good on 36 V (the angle at high current was not measured robustly)",
          min(res_u8[2][2], res_u8[3][2]) > 0.15 * sig)
    if plt:
        fig, axes = plt.subplots(1, 2, figsize=(11, 4.4), sharey=True)
        for ax, d in zip(axes, (d24, d36)):
            for j, I in ((4, 10.0), (8, 30.0), (12, 50.0)):
                ws = np.linspace(1, 2500, 300) * 2 * np.pi / 60
                ax.plot(d["rpm"][:, j], d["Tg"][:, j], "o", color=INK, ms=4, label="measured" if j == 4 else None)
                ax.plot(ws * 60 / 2 / np.pi, predict(res_u8[0][0], ws, I, d["V"], 0), color=ORANGE, lw=1.6, ls="--",
                        label="M0 datasheet only" if j == 4 else None)
                ax.plot(ws * 60 / 2 / np.pi, predict(res_u8[2][0], ws, I, d["V"], 2), color=BLUE, lw=2,
                        label="M2 fitted on 24 V" if j == 4 else None)
                ax.annotate(f"{I:.0f} A", (d["rpm"][1, j], d["Tg"][1, j]), textcoords="offset points", xytext=(4, 6),
                            color=INK2, fontsize=8)
            ax.set_title(f"{d['V']:.0f} V" + (" (held out)" if d["V"] == 36 else " (fitted)"), loc="left", fontsize=10)
            ax.set_xlabel("speed (rpm)")
            ax.set_xlim(0, 2500)
        axes[0].set_ylabel("torque (N m)")
        axes[0].set_ylim(0, 5)
        axes[1].legend(loc="upper right", fontsize=8.5)
        fig.suptitle("T-motor U8Lite KV100: measured dyno map vs simulator", x=0.01, ha="left", fontsize=12, color=INK)
        fig.tight_layout()
        fig.savefig(os.path.join(FIG, "u8_dyno_vs_models.png"), dpi=150)
        plt.close(fig)
        print("  wrote figures/u8_dyno_vs_models.png")

# ---------------------------------------------------------------------------------------------------------------
header("2. Tytan current loop: measured frequency response vs a discrete PI + delay model")
if not os.path.exists(TY):
    print("  skipped: current_trajectory_1250_hz.npy not found")
else:
    c = np.load(TY, allow_pickle=True).item()
    t = np.asarray(c["time"], float)
    keep = np.r_[True, np.diff(t) > 0]
    fs = 1e4
    tg = np.arange(t[keep][0], t[keep][-1], 1 / fs)
    r_ = np.interp(tg, t[keep], np.asarray(c["des_q_current"], float)[keep])
    y_ = np.interp(tg, t[keep], np.asarray(c["q_current"], float)[keep])
    f, Puv = csd(r_, y_, fs=fs, nperseg=4096)
    _, Puu = welch(r_, fs=fs, nperseg=4096)
    _, Pvv = welch(y_, fs=fs, nperseg=4096)
    H, coh = Puv / Puu, np.abs(Puv) ** 2 / (Puu * Pvv)
    band = (f >= 2) & (f <= 1250) & (coh > 0.8)
    R, L = 0.533, 0.387e-3                                   # fitted from the voltage equations (chapter 19)

    def model(th, fq, d=0, fc=1e4):
        kp_bw, ki_rel, g, td = th
        z = np.exp(1j * 2 * np.pi * fq / fc)
        a = np.exp(-R / L / fc)
        G = (1 - a) / R / (z - a)
        C = L * kp_bw * 2 * np.pi + ki_rel * R * kp_bw * 2 * np.pi / fc * z / (z - 1)
        return g * C * z ** -d * G / (1 + C * z ** -d * G) * np.exp(-1j * 2 * np.pi * fq * td)

    fb, Hb = f[band], H[band]
    s = least_squares(lambda x: (lambda e: np.r_[e.real, e.imag])((model(x, fb) - Hb) / np.abs(Hb)),
                      [300, 1.0, 1.0, 1e-4], bounds=([10, 0, 0.5, 0], [5000, 50, 1.5, 2e-3]),
                      x_scale=[100, 0.5, 0.1, 1e-4])
    Hm = model(s.x, fb)
    e_db = float(np.abs(20 * np.log10(np.abs(Hm) / np.abs(Hb))).max())
    e_ph = float(np.abs(np.degrees(np.angle(Hm / Hb))).max())
    mag = 20 * np.log10(np.abs(H))
    f3 = f[np.argmax((mag < -3) & (f > 5))]
    fq = f[f > 0]
    mm = 20 * np.log10(np.abs(model(s.x, fq)))
    f3m = fq[np.argmax((mm < -3) & (fq > 5))]
    print(f"  measured: gain at 10 Hz {mag[np.argmin(abs(f-10))]:.2f} dB, -3 dB at {f3:.0f} Hz (paper: about 346 Hz)")
    print(f"  model: Kp bandwidth {s.x[0]:.0f} Hz, Ki/(R bw) {s.x[1]:.2f}, gain {s.x[2]:.3f}, extra delay "
          f"{s.x[3]*1e6:.0f} us -> -3 dB at {f3m:.0f} Hz; max error {e_db:.2f} dB, {e_ph:.1f} deg (2-1250 Hz)")
    check("a PI + delay model reproduces the measured current loop within 1.5 dB and 10 deg", e_db < 1.5 and e_ph < 10)
    check("the real loop settles at about 89 % of the command (gain < 0.95)", s.x[2] < 0.95)
    if plt:
        fig, (a1, a2) = plt.subplots(2, 1, figsize=(7.2, 5.6), sharex=True)
        a1.semilogx(f[band], mag[band], color=INK, lw=1.2, label="measured (Tytan drive)")
        a1.semilogx(fq, mm, color=BLUE, lw=2, label="PI + delay model")
        a1.axhline(-3, color=AXIS, lw=0.8)
        a1.set_ylabel("magnitude (dB)")
        a1.legend(loc="lower left", fontsize=8.5)
        a2.semilogx(f[band], np.degrees(np.unwrap(np.angle(H[band]))), color=INK, lw=1.2)
        a2.semilogx(fq, np.degrees(np.unwrap(np.angle(model(s.x, fq)))), color=BLUE, lw=2)
        a2.set_ylabel("phase (deg)")
        a2.set_xlabel("frequency (Hz)")
        a2.set_xlim(2, 1250)
        a2.set_ylim(-200, 20)
        a1.set_title("Tytan current loop: commanded -> measured i_q", loc="left", fontsize=11)
        fig.tight_layout()
        fig.savefig(os.path.join(FIG, "tytan_current_loop_bode.png"), dpi=150)
        plt.close(fig)
        print("  wrote figures/tytan_current_loop_bode.png")
done()
