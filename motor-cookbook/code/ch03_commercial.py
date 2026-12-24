"""Chapter 3: commercial motors, their datasheets, and our simulator.
For each datasheet: (1) is it consistent with itself (Kt vs Kv/Ke, no-load speed, stall torque, time constants, Km)?
(2) does our model (DC equivalent and the FOC envelope from motorsim) reproduce the datasheet's operating points?
Values are copied from the sources below (read 2026-12-24); 'pp' = phase to phase. A real-drive check against
measured data is in ch19_real_drive.py (PACE's Tytan drive)."""
import math

import numpy as np

from common import check, done, header
from motorsim import PMSM, Drive, foc_envelope_clip

RPM = 2 * math.pi / 60

from datasheets import SHEETS  # noqa: E402


def ke_from_kv(kv):
    return 60 / (2 * math.pi * kv)          # V s/rad, if Kv is rpm per volt of (line-to-line peak or DC) voltage


rows = []
header("1. is each datasheet consistent with itself?")
for name, d in SHEETS.items():
    print(f"\n  {name}")
    N = d["N"]
    if "Kv" in d:
        ke = ke_from_kv(d["Kv"])
        kt_m = d["Kt"] / N if d["Kt_side"] == "output" else d["Kt"]
        r = kt_m / ke
        conv = ("DC / block (Kt = Ke)" if abs(r - 1) < 0.04 else
                "per A peak, sinusoidal (Kt = 0.866 Ke)" if abs(r - 0.866) < 0.05 else
                "per A rms (Kt = 1.225 Ke)" if abs(r - 1.225) < 0.05 else "none of the standard ones")
        print(f"    Kt / Ke(from Kv) = {r:.3f} -> convention: {conv}")
        d["_ratio"] = r
        n0_kv = d["Kv"] * d["V"] / N
        print(f"    no-load speed: Kv V / N = {n0_kv:.0f} rpm, sheet {d['n0']} rpm ({(d['n0']/n0_kv-1)*100:+.1f} %)")
        d["_n0_err"] = d["n0"] / n0_kv - 1
    if "Ke_krpm" in d:
        print(f"    Ke {d['Ke_krpm']} V/krpm = {d['Ke_krpm']/1000/RPM:.4f} V s/rad vs Kv -> {ke:.4f} "
              f"({(d['Ke_krpm']/1000/RPM/ke-1)*100:+.1f} %): Kv and Ke disagree")
    if "R_pp" in d and "T_stall" in d:
        T_st = d["Kt"] * d["V"] / d["R_pp"]
        print(f"    stall torque Kt V / R_pp = {T_st*1e3:.0f} mN m, sheet {d['T_stall']*1e3:.0f} ({(d['T_stall']/T_st-1)*100:+.1f} %)")
        d["_stall_err"] = d["T_stall"] / T_st - 1
    if "tau_m" in d and "R_pp" in d:
        kt_m = d["Kt"]
        tm = d["J"] * d["R_pp"] / kt_m**2
        print(f"    mechanical time constant J R / Kt^2 = {tm*1e3:.2f} ms, sheet {d['tau_m']*1e3:.2f} ms")
        d["_tm_err"] = d["tau_m"] / tm - 1
    if "tau_e" in d:
        print(f"    electrical time constant L/R = {d['L_pp']/d['R_pp']*1e3:.2f} ms, sheet {d['tau_e']*1e3:.2f} ms")
    if "Km" in d:
        print(f"    Km = Kt / sqrt(R) = {d['Kt']/math.sqrt(d['R_pp']):.3f}, sheet {d['Km']}")
    if "I_peak" in d and "T_peak" in d:
        kt_out = d["Kt"] if d["Kt_side"] == "output" else d["Kt"] * N
        print(f"    peak torque: Kt (x N if motor side) x I_peak = {kt_out*d['I_peak']:.1f} N m, sheet {d['T_peak']} N m"
              f"  -> Kt is {'output-side' if abs(d['Kt']*d['I_peak']/d['T_peak']-1) < 0.15 else 'motor-side' if abs(kt_out*d['I_peak']/d['T_peak']-1) < 0.2 else 'unclear'}")
    if "P_nom" in d:
        P = d["T_nom"] * d["n_nom"] * RPM
        print(f"    nominal power T n = {P:.0f} W, sheet {d['P_nom']} W; nominal torque/current = {d['T_nom']/d['I_nom']:.2f} "
              f"N m/A vs Kt {d['Kt']}")
    if "eta_max" in d and "I0" in d:
        eta = (1 - math.sqrt(d["I0"] / d["I_stall"])) ** 2
        print(f"    max efficiency (1 - sqrt(I0/I_stall))^2 = {eta*100:.1f} %, sheet {d['eta_max']*100:.1f} %")
        d["_eta_err"] = eta - d["eta_max"]

m70 = SHEETS["maxon EC45 flat 70W 24V"]
check("maxon: Kt = Ke (DC convention) within 1 %", abs(m70["_ratio"] - 1) < 0.01, f"{m70['_ratio']:.4f}")
check("maxon: stall torque = Kt V / R_pp within 1 % (both windings)",
      all(abs(SHEETS[k]["_stall_err"]) < 0.01 for k in ("maxon EC45 flat 70W 24V", "maxon EC45 flat 70W 48V")))
check("maxon: mechanical time constant = J R / Kt^2 within 1 %", abs(m70["_tm_err"]) < 0.01)
check("maxon: max efficiency from the DC model within 1 point", abs(m70["_eta_err"]) < 0.01)
check("CubeMars and MyActuator: no-load speed is exactly Kv V / N (computed, not measured: no R I drop)",
      all(abs(SHEETS[k]["_n0_err"]) < 0.01 for k in ("CubeMars AK80-9 KV100", "MyActuator RMD-X8 PRO V2",
                                                     "MyActuator RMD-X8 V2")))

header("2. our simulator with datasheet parameters vs the datasheet's operating points")
print("  FOC envelope (motorsim.foc_envelope_clip): Ke from Kv taken as line-to-line peak -> psi = Ke / (sqrt(3) p),")
print("  phase R and L = pp / 2 (or R as printed when unlabeled), SVPWM limit Vdc / sqrt(3), current limit = peak or stall.")
print(f"  {'motor':26} {'no-load (sim / sheet)':>24} {'torque at nominal speed: sim limit vs sheet nominal':>52}")
env_ok = []
for name, d in SHEETS.items():
    if "Kv" not in d or "p" not in d:
        continue
    ke = ke_from_kv(d["Kv"])
    psi = ke / (math.sqrt(3) * d["p"])
    R_ph = d["R_pp"] / 2 if "R_pp" in d else d["R"]
    L_ph = d["L_pp"] / 2
    mot = PMSM(p=d["p"], Rs=R_ph, Ld=L_ph, Lq=L_ph, psi=psi, Jr=d["J"])
    Ilim = d.get("I_peak", d.get("I_stall", 4 * d["I_nom"]))
    drv = Drive(Vdc=d["V"], Imax=Ilim, N=d["N"])
    w_nom = d["n_nom"] * RPM                     # joint (output) speed
    t_env = float(foc_envelope_clip(1e9, np.float64(w_nom), mot, drv))
    # no-load: speed where the envelope reaches 0 torque
    ws = np.linspace(0, 2 * d["n0"] * RPM, 4001)
    t = np.array([float(foc_envelope_clip(1e9, np.float64(w), mot, drv)) for w in ws])
    w0 = ws[np.argmax(t <= 1e-9)]
    print(f"  {name:26} {w0/RPM:9.0f} / {d['n0']:5.0f} rpm      {t_env:8.2f} N m (sim max, Kt from Kv) vs {d['T_nom']:6.2f} N m "
          f"nominal -> {'inside' if d['T_nom'] <= t_env else 'OUTSIDE'}")
    env_ok.append((name, d["T_nom"] <= t_env, abs(w0 / RPM / (d["Kv"] * d["V"] / d["N"]) - 1)))
check("the simulated no-load speed is Kv V / N for every motor (SVPWM + Kv as line-to-line peak)",
      all(e[2] < 0.01 for e in env_ok))
check("every datasheet nominal point lies inside the simulated envelope", all(e[1] for e in env_ok))

header("3. what the simulator cannot check from these sheets")
u = SHEETS["Unitree GO-M8010-6"]
print(f"  Unitree GO-M8010-6: Kt {u['Kt']} N m/A x {u['I_peak']} A = {u['Kt']*u['I_peak']:.1f} N m vs {u['T_peak']} N m peak"
      f" ({(u['T_peak']/(u['Kt']*u['I_peak'])-1)*100:+.0f} %); no R, L, pole pairs or Kv published, so the envelope"
      f" (30 rad/s at 24 V) cannot be derived")
print("  none of the sheets gives a measured torque-speed curve with test conditions (bus voltage, temperature) in")
print("  text form (the extracted MyActuator chart holds only axis ticks; maxon's plot is the thermal operating range),")
print("  so the high-speed, voltage-limited part of the envelope is not tested by any of them: see ch19_real_drive.py")
done()
