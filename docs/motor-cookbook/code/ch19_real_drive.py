"""Chapter 19: a real drive against its datasheet and against our model.
Data: PACE's single Tytan hip drive (ETH), 10 kHz logs of dq currents, duty cycles, bus voltage, motor angle and
speed (pace.zip: pace_data/1_in_air/single_drive/trajectories.npy; put it in data/pace/single_drive/ or set
PACE_SINGLE_DRIVE). Datasheet: PACE Table 2 (Tytan hips): gear 5.6, k_i 0.59 N m/A, R 1.04 ohm, 48 V, motor torque
25 N m, motor speed 94 rad/s. Steps: conventions from the data, parameters from the voltage equations, then our dq
model replayed with the measured voltages and speed (datasheet values vs fitted), then the torque-speed envelope."""
import os

import numpy as np

from common import check, done, header

from paths import data_path  # noqa: E402
path = os.environ.get("PACE_SINGLE_DRIVE", data_path("pace/single_drive/trajectories.npy"))
if not os.path.exists(path):
    print(f"skipped: {path} not found (extract pace.zip: pace_data/1_in_air/single_drive/trajectories.npy)")
    raise SystemExit(0)
DS = dict(gear=5.6, ki=0.59, R=1.04, V=48.0, tau_max=25.0, w_max=94.0)
FS = 1e4

tr = np.load(path, allow_pickle=True).item()


def load(load_name="high_mass", gains="p_250_d_10"):
    """Uniform 10 kHz grid (the log has jitter and repeated stamps)."""
    x = {k: np.asarray(v, float) for k, v in tr[load_name][gains].items()}
    keep = np.r_[True, np.diff(x["time"]) > 0]
    x = {k: v[keep] for k, v in x.items()}
    tg = np.arange(x["time"][0], x["time"][-1], 1 / FS)
    return {k: np.interp(tg, x["time"], v) for k, v in x.items()}


def clarke(u, v, w):
    return (2 * u - v - w) / 3, (v - w) / np.sqrt(3)


g = load()
header("1. conventions found in the data (high mass, P 250 / D 10)")
ia, ib = clarke(g["phase_current_u"], g["phase_current_v"], g["phase_current_w"])
m = np.hypot(ia, ib) > 5
th_e = np.arctan2(ib, ia) - np.arctan2(g["current_q"], g["current_d"])
coh = []
for p in range(1, 41):
    for s in (1, -1):
        z = np.mean(np.exp(1j * (th_e[m] - s * p * g["motor_pos"][m])))
        coh.append((abs(z), p, s, np.angle(z)))
coh.sort(reverse=True)
c0, p, sgn, off = coh[0]
print(f"  pole pairs {p} (coherence {c0:.3f}; next best {coh[1][0]:.3f} at p = {coh[1][1]})")
print(f"  motor angle / joint angle = {np.polyfit(g['dof_pos'], g['motor_pos'], 1)[0]:.3f} (datasheet gear {DS['gear']})")
k_drive = np.polyfit(g["current_q"], g["dof_torque"], 1)[0] / DS["gear"]
print(f"  logged joint torque = {k_drive * DS['gear']:.3f} * i_q: it is computed from current ({k_drive:.3f} N m/A "
      f"at the motor), not measured")
check("13 pole pairs, clearly", p == 13 and c0 > 0.9 and coh[1][0] < 0.7)

header("2. motor parameters from the voltage equations (surface PM: Ld = Lq = L)")
vu, vv, vw = (g[f"duty_cycle_{k}"] * g["bus_voltage"] for k in "UVW")
va, vbt = clarke(vu, vv, vw)
i_d, i_q = g["current_d"], g["current_q"]
did, diq = np.gradient(i_d, 1 / FS), np.gradient(i_q, 1 / FS)
n = len(i_d)
best = None
for alag in range(-4, 3):                                     # angle log skew, samples
    th = sgn * p * np.roll(g["motor_pos"], alag) + off
    we_ = np.gradient(np.unwrap(th), 1 / FS)
    vd_ = va * np.cos(th) + vbt * np.sin(th)
    vq_ = -va * np.sin(th) + vbt * np.cos(th)
    for lag in range(0, 4):                                   # voltage applied `lag` samples before
        Vd, Vq = np.roll(vd_, lag), np.roll(vq_, lag)
        A = np.zeros((2 * n, 3)); y = np.r_[Vd, Vq]
        A[:n, 0], A[n:, 0] = i_d, i_q                         # R
        A[:n, 1], A[n:, 1] = did - we_ * i_q, diq + we_ * i_d  # L
        A[n:, 2] = we_                                        # psi
        sel = np.r_[np.arange(1000, n - 1000), n + np.arange(1000, n - 1000)]
        c, *_ = np.linalg.lstsq(A[sel], y[sel], rcond=None)
        res = np.sqrt(np.mean((A[sel] @ c - y[sel]) ** 2))
        if best is None or res < best[0]:
            best = (res, lag, c, alag, vd_, vq_, we_)
res, lag, (R, L, psi), alag, vd, vq, we = best
print(f"  angle log skew {alag} samples ({alag*100} us)")

kt = 1.5 * p * abs(psi)
sgn_psi = np.sign(psi)                                       # direction convention of this frame
print(f"  best voltage lag {lag} samples ({lag*100} us); residual {res:.2f} V")
print(f"  fitted: phase R {R:.3f} ohm, L {L*1e3:.3f} mH, |psi| {abs(psi)*1e3:.2f} mWb -> k_t = 1.5 p psi = {kt:.3f} N m/A")
print(f"  datasheet: R {DS['R']} ohm (line-to-line would give phase {DS['R']/2:.2f}), k_i {DS['ki']} N m/A")
print(f"  coil at {g['coil_temperature'].mean():.1f} C: copper raises R by {0.0039*(g['coil_temperature'].mean()-25)*100:.0f} % "
      f"over 25 C")
check("k_t from the back-EMF agrees with the datasheet k_i within 5 %", abs(kt / DS["ki"] - 1) < 0.05, f"{kt:.3f}")
check("the datasheet R is line-to-line: phase R = R/2 within 10 %", abs(R / (DS["R"] / 2) - 1) < 0.10, f"{R:.3f}")
check("the inductance is physical (positive)", L > 0)

header("3. our dq model replayed with the measured voltages and speed")


def replay(Rm, Lm, psim, n=None):
    """Integrate the dq current model (exact for constant v and we over one 100 us sample), voltages lagged."""
    Vd, Vq = np.roll(vd, lag), np.roll(vq, lag)
    n = n or len(i_d)
    xd, xq = i_d[0], i_q[0]
    out = np.zeros((n, 2))
    h = 1 / FS / 10
    for k in range(n):
        for _ in range(10):
            dd = (Vd[k] - Rm * xd + we[k] * Lm * xq) / Lm
            dqq = (Vq[k] - Rm * xq - we[k] * (Lm * xd + psim)) / Lm
            xd, xq = xd + h * dd, xq + h * dqq
        out[k] = xd, xq
    return out


N = len(i_q)                                                  # the whole 25 s
models = {"fitted": (R, L, psi),
          "datasheet R as phase, k_i (L fitted)": (DS["R"], L, sgn_psi * DS["ki"] / (1.5 * p)),
          "datasheet R/2, k_i (L fitted)": (DS["R"] / 2, L, sgn_psi * DS["ki"] / (1.5 * p))}
err = {}
for name, (Rm, Lm, pm) in models.items():
    out = replay(Rm, Lm, pm, N)
    err[name] = np.sqrt(np.mean((out[:, 1] - i_q[:N]) ** 2))
    print(f"  {name:40}: i_q RMSE {err[name]:.2f} A (measured i_q RMS {np.sqrt(np.mean(i_q[:N]**2)):.2f} A)")
check("the fitted model predicts the measured current better than the datasheet values read as phase values",
      err["fitted"] < err["datasheet R as phase, k_i (L fitted)"])
check("datasheet values with the line-to-line reading are close to the fit (within 1.5x its error)",
      err["datasheet R/2, k_i (L fitted)"] < 1.5 * err["fitted"])

header("4. torque-speed envelope: datasheet line vs physics vs measurement")
vmax = g["bus_voltage"] / np.sqrt(3)
w_nl_phys = np.median(vmax) / (p * abs(psi))
w_m = np.abs(g["motor_vel"])
sat = np.hypot(vd, vq) > 0.97 * vmax
print(f"  no-load motor speed: datasheet {DS['w_max']} rad/s; physics Vbus/sqrt3 / (p psi) = {w_nl_phys:.1f} rad/s"
      f" (bus {np.median(g['bus_voltage']):.1f} V, sagging to {g['bus_voltage'].min():.1f} V)")
print(f"  measured: max motor speed {w_m.max():.1f} rad/s; voltage saturated {sat.mean()*100:.1f} % of the time")
tau_m = kt * np.abs(i_q)
fast = w_m > 50
if fast.any():
    a = (p * w_m[fast] * L) ** 2 + R ** 2
    b = R * p * w_m[fast] * abs(psi)
    c_ = (p * w_m[fast] * abs(psi)) ** 2 - vmax[fast] ** 2
    iq_lim = (-b + np.sqrt(np.clip(b * b - a * c_, 0, None))) / a
    over_phys = np.mean(tau_m[fast] > kt * iq_lim * 1.05)
    lin = DS["tau_max"] * 27 / 25 * (1 - w_m[fast] / DS["w_max"])            # the authors' simulation line (27, 94)
    margin = np.median(lin - tau_m[fast])
    print(f"  above 50 rad/s: {over_phys*100:.1f} % of samples exceed the physics envelope by > 5 %; the datasheet-line "
          f"limit lies a median {margin:.1f} N m above the measured torque")
check("the datasheet's 94 rad/s is not reachable at this bus voltage without field weakening",
      w_nl_phys < 0.85 * DS["w_max"] and w_m.max() < 0.85 * DS["w_max"])
done()
