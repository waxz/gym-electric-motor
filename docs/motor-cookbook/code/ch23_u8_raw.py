"""Chapter 23: the U8Lite KV100 dyno's real currents. The raw logs (40 kHz phase currents and line voltages, about
2.9 s per operating point) have no rotor angle, so dq currents are measured by steady-state phasor analysis:
  1. the fundamental of the current and voltage space vectors at the electrical frequency (refined around
     rpm * 21 / 60 by maximizing the current fundamental);
  2. back-EMF E = V - (R + j we L) I with the equivalent-wye R, L (Lee et al.: terminal 186 mOhm, 138 uH, halved);
  3. E lies on the q axis of a PMSM: i_q = projection of I on E, i_d = the perpendicular part;
  4. checks: electromagnetic torque 1.5 Re(E I*) / w_m against the dyno's torque sensor; flux |E| / we.
Data: data/u8_kv100_dyno/raw/{24V,36V}/<rpm>RPM<A>A_{daq,trq}.lvm (10, 30, 50 A; all speeds); results cached in
data/u8_kv100_dyno/raw/phasors.npz."""
import glob
import os
import re

import numpy as np

from common import check, done, header

from paths import data_path  # noqa: E402
RAW = data_path("u8_kv100_dyno/raw")
CACHE = data_path("u8_kv100_dyno/raw/phasors_v2.npz")
P, R_Y, L_Y = 21, 0.186 / 2, 138e-6 / 2
if not os.path.exists(CACHE) and not glob.glob(os.path.join(RAW, "24V", "*_daq.lvm")):
    print("skipped: neither the phasor cache nor the raw logs (data/u8_kv100_dyno/raw) were found"); raise SystemExit(0)


def read_lvm(path):
    """LabVIEW .lvm text: the numeric rows after the last X_Value heading (tab separated, empty fields dropped)."""
    with open(path, "r", errors="replace") as f:
        lines = f.read().splitlines()
    k = max(i for i, l in enumerate(lines) if l.startswith("X_Value"))
    return np.array([[float(x) for x in l.split("\t") if x.strip()] for l in lines[k + 1:] if l.strip()], float)


def analyse(daq_path, trq_path, rpm_set):
    d = read_lvm(daq_path)
    t, ia, ib, ic, vab, vbc, vca, idc, vdc = (d[:, j] for j in range(9))
    i_ab = (2 * ia - ib - ic) / 3 + 1j * (ib - ic) / np.sqrt(3)
    va, vb, vc = (vab - vca) / 3, (vbc - vab) / 3, (vca - vbc) / 3        # equivalent wye phase voltages
    v_ab = (2 * va - vb - vc) / 3 + 1j * (vb - vc) / np.sqrt(3)
    # steady window: 4000-sample blocks with current RMS > 80 % of the maximum, then the middle 60 % of those
    nb = len(t) // 4000
    rms = np.array([np.sqrt(np.mean(np.abs(i_ab[k * 4000:(k + 1) * 4000]) ** 2)) for k in range(nb)])
    on = np.where(rms > 0.8 * rms.max())[0]
    a, b = on[0] * 4000, (on[-1] + 1) * 4000
    a, b = a + (b - a) // 5, b - (b - a) // 5
    tt, I_, V_ = t[a:b], i_ab[a:b], v_ab[a:b]
    f0 = rpm_set * P / 60
    best = None
    for s in (1, -1):                                                     # phase sequence
        for f in np.linspace(0.97 * f0, 1.03 * f0, 121):
            ph = np.exp(-1j * s * 2 * np.pi * f * tt)
            amp = abs(np.mean(I_ * ph))
            if best is None or amp > best[0]:
                best = (amp, s, f)
    _, s, fe = best
    ph = np.exp(-1j * s * 2 * np.pi * fe * tt)
    I, V = np.mean(I_ * ph), np.mean(V_ * ph)                              # fundamental phasors (peak, wye)
    we = 2 * np.pi * fe
    E = V - (R_Y + 1j * we * L_Y) * I
    q = E / abs(E)
    i_q, i_d = (I * np.conj(q)).real, -(I * np.conj(q)).imag
    w_m = we / P
    T_em = 1.5 * (E * np.conj(I)).real / w_m
    thd = np.sqrt(max(np.mean(np.abs(I_) ** 2) - abs(I) ** 2, 0)) / abs(I)
    tr = read_lvm(trq_path)
    n = len(tr)
    T_meas = float(np.mean(tr[n // 5: 4 * n // 5, 2]))
    return dict(rpm=rpm_set, fe=fe, I=abs(I), i_q=i_q, i_d=i_d, psi=abs(E) / we, T_em=T_em, T_meas=T_meas,
                thd=thd, V=abs(V), vdc=float(np.mean(vdc[a:b])), seq=s, Ic=I, Vc=V)


if os.path.exists(CACHE):
    res = dict(np.load(CACHE, allow_pickle=True))["res"].item()
else:
    res = {}
    for vdir in ("24V", "36V"):
        for daq in sorted(glob.glob(os.path.join(RAW, vdir, "*_daq.lvm"))):
            m = re.match(r"(\d+)RPM(\d+)A_daq", os.path.basename(daq))
            rpm, amps = int(m.group(1)), int(m.group(2))
            trq = daq.replace("_daq", "_trq")
            if os.path.exists(trq):
                res[(vdir, amps, rpm)] = analyse(daq, trq, rpm)
    np.savez(CACHE, res=np.array(res, dtype=object))

header("measured dq currents at speed (steady-state phasors; i_q, i_d in A peak; torque in N m)")
for vdir in ("24V", "36V"):
    for amps in (10, 30, 50):
        keys = sorted(k for k in res if k[0] == vdir and k[1] == amps)
        print(f"\n  {vdir}, setpoint {amps} A:  rpm  |I|pk  |I|rms   i_q    i_d   angle  psi(mWb)  T_em  T_meas  THD")
        for k in keys:
            r = res[k]
            ang = np.degrees(np.arctan2(-r["i_d"], r["i_q"]))
            print(f"  {'':18}{r['rpm']:5d} {r['I']:5.1f} {r['I']/np.sqrt(2):6.1f} {r['i_q']:6.1f} {r['i_d']:6.1f} "
                  f"{ang:6.1f} {r['psi']*1e3:7.2f} {r['T_em']:6.2f} {r['T_meas']:6.2f} {r['thd']*100:5.1f}%")

header("checks")
mid = [r for k, r in res.items() if 300 <= k[2] <= 800]
ratio = np.array([r["T_meas"] / r["T_em"] for r in mid if r["T_em"] > 0.3])
print(f"  torque sensor / electromagnetic torque from phasors, 300-800 rpm: median {np.median(ratio):.3f} "
      f"(spread {np.percentile(ratio, 10):.3f}-{np.percentile(ratio, 90):.3f})")
check("the phasor torque agrees with the torque sensor within 15 % (mid speeds)", abs(np.median(ratio) - 1) < 0.15)
psi = np.array([r["psi"] for k, r in res.items() if k[1] == 10 and 500 <= k[2] <= 1200])
print(f"  flux linkage at 10 A, 500-1200 rpm: {psi.mean()*1e3:.2f} mWb (+-{psi.std()*1e3:.2f}); datasheet Kv 100 as "
      f"line-to-line peak -> {60/(2*np.pi*100)/np.sqrt(3)/P*1e3:.2f} mWb (equivalent Kv {60/(2*np.pi*np.sqrt(3)*P*psi.mean()):.0f} rpm/V)")


def angle(r, Rf=1.0, Lf=1.0):
    """current angle from the q axis (deg, negative = lagging) with R and L scaled by Rf, Lf"""
    we = 2 * np.pi * r["fe"]
    E = r["Vc"] - (Rf * R_Y + 1j * we * Lf * L_Y) * r["Ic"]
    return float(np.degrees(np.angle(r["Ic"] / E)))


header("how robust is the measured angle? (R and L each +-30 %)")
robust = {}
for k, r in sorted(res.items()):
    spread = max(abs(angle(r, rf, lf) - angle(r)) for rf in (0.7, 1.3) for lf in (0.7, 1.3))
    robust[k] = spread < 10.0
for amps in (10, 30, 50):
    ok = [k[2] for k in sorted(res) if k[1] == amps and k[0] == "24V" and robust[k]]
    print(f"  {amps} A (24 V): angle within +-10 deg for R, L +-30 % at {len(ok)} of 15 speeds"
          + (f" ({min(ok)}-{max(ok)} rpm)" if ok else ""))

header("the current-vector lag: a fixed time delay?")
lag = {}
for vdir in ("24V", "36V"):
    for amps in (10, 30):
        ks = [k for k in sorted(res) if k[0] == vdir and k[1] == amps and robust[k] and res[k]["T_em"] > 0.05]
        if len(ks) < 3:
            print(f"  {vdir}, {amps} A: only {len(ks)} speeds with a robust angle (R I dominates the back-EMF): no fit")
            continue
        we = np.array([2 * np.pi * res[k]["fe"] for k in ks])
        ang = np.radians([angle(res[k]) for k in ks])
        A = np.stack([np.ones_like(we), we], 1)
        (a0, slope), *_ = np.linalg.lstsq(A, ang, rcond=None)
        resid = np.degrees(np.sqrt(np.mean((A @ [a0, slope] - ang) ** 2)))
        lag[(vdir, amps)] = -slope
        print(f"  {vdir}, {amps} A: angle = {np.degrees(a0):+.1f} deg - we x {-slope*1e6:.0f} us  (fit residual "
              f"{resid:.1f} deg, {len(ks)} speeds)")
check("the lag is a time delay of 0.3-0.6 ms at 10 A on both buses",
      all(0.3e-3 < lag[(v, 10)] < 0.6e-3 for v in ("24V", "36V")))

header("where the torque goes at 10 A, 1000 rpm")
for vdir in ("24V", "36V"):
    r, r0 = res[(vdir, 10, 1000)], res[(vdir, 10, 200)]
    kt_eff = 1.5 * P * r["psi"]
    print(f"  {vdir}: torque at 200 rpm {r0['T_meas']:.2f} N m; at 1000 rpm the full current on the q axis would give "
          f"{kt_eff*r['I']:.2f}, the lagging current gives {r['T_em']:.2f} (electromagnetic), the sensor reads "
          f"{r['T_meas']:.2f}: angle costs {kt_eff*r['I']-r['T_em']:.2f} N m, speed-dependent losses "
          f"{r['T_em']-r['T_meas']:.2f} N m")

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    BLUE, ORANGE, INK, INK2, GRID, AXIS = "#257de0", "#f47230", "#191919", "#666666", "#e7e7e7", "#c2c2c2"
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": AXIS, "axes.labelcolor": INK2, "xtick.color": INK2,
                         "ytick.color": INK2, "axes.grid": True, "grid.color": GRID, "axes.spines.top": False,
                         "axes.spines.right": False, "legend.frameon": False, "legend.labelcolor": INK2})
    fig, ax = plt.subplots(figsize=(7.4, 4.6))
    for vdir, col in (("24V", BLUE), ("36V", ORANGE)):
        for amps, mk in ((10, "o"), (30, "s")):
            ks = [k for k in sorted(res) if k[0] == vdir and k[1] == amps and res[k]["T_em"] > 0.05]
            x = [res[k]["rpm"] for k in ks]
            y = [angle(res[k]) for k in ks]
            filled = [robust[k] for k in ks]
            ax.plot(x, y, color=col, lw=1.2, alpha=0.6)
            ax.scatter([xi for xi, f in zip(x, filled) if f], [yi for yi, f in zip(y, filled) if f], color=col,
                       marker=mk, s=28, zorder=3, label=f"{vdir[:-1]} V, {amps} A")
            ax.scatter([xi for xi, f in zip(x, filled) if not f], [yi for yi, f in zip(y, filled) if not f],
                       facecolors="white", edgecolors=col, marker=mk, s=28, zorder=3)
    rpm = np.linspace(0, 1700, 50)
    ax.plot(rpm, -np.degrees(rpm * P * 2 * np.pi / 60 * 0.39e-3), color=INK2, ls="--", lw=1,
            label="0.39 ms delay (10 A fit)")
    ax.axhline(0, color=AXIS, lw=0.8)
    ax.set_xlabel("speed (rpm)")
    ax.set_ylabel("current angle from the q axis (deg)")
    ax.set_ylim(-100, 40)
    ax.set_title("U8Lite KV100 on its drive: the current vector lags at speed", loc="left", fontsize=11)
    ax.legend(loc="lower left", fontsize=8.5, ncol=2)
    ax.text(0.99, 0.97, "open markers: angle not robust to R, L +-30 %", transform=ax.transAxes, ha="right",
            va="top", color=INK2, fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "figures", "u8_current_angle.png"),
                dpi=150)
    print("  wrote figures/u8_current_angle.png")
except ImportError:
    pass
done()
