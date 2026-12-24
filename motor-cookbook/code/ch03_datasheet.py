"""Chapter 3: datasheet constants. Kv <-> Ke, SI Kt = Ke, three-phase conventions, consistency checks."""
import numpy as np

from common import check, done, header

header("Kv and Ke")
Kv = 95.49  # rpm/V
Ke = 60 / (2 * np.pi * Kv)
print(f"  Kv = {Kv} rpm/V -> Ke = 60/(2 pi Kv) = {Ke:.4f} V s/rad, so Kt = {Ke:.4f} N m/A (DC motor, SI)")
check("Kv 95.49 rpm/V is K = 0.1 SI", abs(Ke - 0.1) < 1e-4)

header("three-phase sinusoidal PMSM: which current, which voltage")
p, psi = 7, 0.0105                # pole pairs, flux linkage amplitude (Wb)
wm = 50.0                         # mechanical speed, rad/s
t = np.linspace(0, 2 * np.pi / (p * wm), 20001)[:-1]
th = p * wm * t
e = np.stack([p * wm * psi * np.cos(th - k * 2 * np.pi / 3) for k in range(3)])   # phase back-EMF
I_pk = 10.0
i = np.stack([I_pk * np.cos(th - k * 2 * np.pi / 3) for k in range(3)])            # current in phase with EMF
torque = np.mean(np.sum(e * i, 0)) / wm
e_ll = e[0] - e[1]
r = lambda x: np.sqrt(np.mean(x**2))
Kt_pk, Kt_rms = torque / I_pk, torque / r(i[0])
Ke_ll_pk, Ke_ll_rms, Ke_ph_pk = e_ll.max() / wm, r(e_ll) / wm, e[0].max() / wm
print(f"  torque {torque:.4f} N m = 1.5 p psi I_pk = {1.5*p*psi*I_pk:.4f}")
print(f"  Kt per A peak {Kt_pk:.4f}, per A rms {Kt_rms:.4f}; Ke phase-peak {Ke_ph_pk:.4f}, "
      f"line-line peak {Ke_ll_pk:.4f}, line-line rms {Ke_ll_rms:.4f} V s/rad")
check("torque = 1.5 p psi I_peak", abs(torque - 1.5 * p * psi * I_pk) < 1e-9)
check("Kt [N m/A rms] = sqrt(3) Ke [V_LL,rms s/rad]", abs(Kt_rms / Ke_ll_rms - np.sqrt(3)) < 1e-6,
      f"ratio {Kt_rms/Ke_ll_rms:.5f}")
check("Kt [N m/A peak] = 1.5 Ke [V_phase,peak s/rad] = 1.5 p psi", abs(Kt_pk / Ke_ph_pk - 1.5) < 1e-6)

header("datasheet consistency check (a made-up datasheet with one wrong line)")
ds = dict(V=48.0, R_ll=0.5, Kt_rms=0.30, Kv_rpm_per_V=40.0, no_load_rpm=1900.0, stall_torque=50.0)
Ke_ll_rms_from_kv = 60 / (2 * np.pi * ds["Kv_rpm_per_V"]) / np.sqrt(2)   # Kv usually: V_LL,peak (or DC)
implied_Kt = np.sqrt(3) * Ke_ll_rms_from_kv
implied_no_load = ds["Kv_rpm_per_V"] * ds["V"]
# stall: phase current rms I = V_LL,rms / (sqrt(3) R_ph) with R_ph = R_ll/2 and V_LL,rms = V / sqrt(2) (SVPWM peak)
I_stall_rms = (ds["V"] / np.sqrt(2)) / (np.sqrt(3) * ds["R_ll"] / 2)
implied_stall = ds["Kt_rms"] * I_stall_rms
print(f"  Kt implied by Kv: {implied_Kt:.3f} N m/A rms (sheet {ds['Kt_rms']})")
print(f"  no-load speed implied by Kv: {implied_no_load:.0f} rpm (sheet {ds['no_load_rpm']:.0f}, ~5 % below is normal)")
print(f"  stall torque implied by Kt, R, V: {implied_stall:.0f} N m (sheet {ds['stall_torque']}) -> "
      "the sheet claims more than this bus and resistance can drive: wrong, or quoted at another voltage")
check("Kt and Kv agree within 15 % (they usually do once conventions match)",
      abs(implied_Kt / ds["Kt_rms"] - 1) < 0.15, f"{implied_Kt/ds['Kt_rms']:.2f}")
check("the line that does not fit is found", ds["stall_torque"] > 1.5 * implied_stall)

header("motor constant Km: torque per square root of copper loss")
for name, Kt, Rr in [("motor A", 0.10, 0.25), ("motor B (2x turns)", 0.20, 1.00)]:
    Km = Kt / np.sqrt(Rr)
    print(f"  {name}: Kt {Kt}, R {Rr} -> Km = {Km:.3f} N m/sqrt(W); 4 N m costs {(4/Km)**2:.0f} W")
check("rewinding changes Kt and R but not Km", abs(0.10 / np.sqrt(0.25) - 0.20 / np.sqrt(1.0)) < 1e-12)
done()
