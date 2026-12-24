"""Chapter 9: the torque-speed envelope of a PMSM. Current circle, voltage ellipse, MTPA and field weakening,
on gym-electric-motor's default interior-PM motor; and what the linear DC line and the v_d = 0 shortcut miss."""
import numpy as np

from common import check, done, header
from motorsim import gem_default_pmsm

m = gem_default_pmsm()
Vdc, Imax = 300.0, 240.0                  # GEM nominal bus and current
Vmax = Vdc / np.sqrt(3)
ang = np.linspace(0, np.pi, 1441)         # current angle from +q axis toward -d
mag = np.linspace(0, Imax, 241)
A, M = np.meshgrid(ang, mag)
ID, IQ = -M * np.sin(A), M * np.cos(A)
TQ = 1.5 * m.p * (m.psi + (m.Ld - m.Lq) * ID) * IQ


def tmax(wm, fw=True, vd_zero=False):
    we = m.p * wm
    vd = m.Rs * ID - we * m.Lq * IQ
    vq = m.Rs * IQ + we * (m.Ld * ID + m.psi)
    ok = (vq**2 <= Vmax**2) if vd_zero else (vd**2 + vq**2 <= Vmax**2)
    if not fw:
        ok = ok & (np.abs(ID) < 1e-9)
    return np.where(ok, TQ, -np.inf).max()


header("MTPA at standstill")
t_id0 = tmax(0.0, fw=False); t_mtpa = tmax(0.0)
print(f"  at {Imax:.0f} A: i_d = 0 gives {t_id0:.1f} N m, MTPA gives {t_mtpa:.1f} N m (+{(t_mtpa/t_id0-1)*100:.0f} %)")
check("MTPA beats i_d = 0 on an interior-PM motor", t_mtpa > 1.1 * t_id0)

header("envelope")
speeds = np.linspace(0, 1600, 81)
fw = np.array([tmax(w) for w in speeds]); nofw = np.array([tmax(w, fw=False) for w in speeds])
vd0 = np.array([tmax(w, fw=False, vd_zero=True) for w in speeds])     # i_d = 0, as in the shortcut
top = lambda tt: speeds[np.where(tt > 1.0)[0].max()]
base = speeds[np.argmax(fw < 0.98 * fw[0])]
print(f"  base speed {base:.0f} rad/s; top speed with i_d = 0 {top(nofw):.0f} rad/s, with field weakening "
      f"{top(fw):.0f} rad/s")
for w in [0, 200, 400, 600, 800, 1000]:
    k = np.argmin(abs(speeds - w))
    print(f"  {w:5.0f} rad/s: MTPA+FW {fw[k]:6.1f} N m, i_d = 0 {max(nofw[k], 0):6.1f}, i_d = 0 with 'v_d = 0' {max(vd0[k], 0):6.1f}")
check("field weakening extends the speed range", top(fw) > 1.3 * top(nofw))
k = np.argmin(abs(speeds - 500))
k = np.argmin(abs(speeds - 400))
check("ignoring v_d (|v_q| <= Vmax only) overestimates the i_d = 0 torque at speed", vd0[k] > 1.2 * nofw[k],
      f"{vd0[k]:.0f} vs {nofw[k]:.0f} N m at 400 rad/s")

header("the DC line from back-EMF and resistance only (what a DCMotor-style clip assumes)")
stall = 1.5 * m.p * m.psi * Vmax / m.Rs
w0 = Vmax / (m.p * m.psi)
lin = np.clip(stall * (1 - speeds / w0), 0, nofw[0])
err = np.abs(lin - nofw.clip(0))
k = np.argmax(err)
print(f"  electrical stall {stall:.0f} N m, no-load {w0:.0f} rad/s, capped at {nofw[0]:.1f} N m: worst error "
      f"{err.max():.0f} N m at {speeds[k]:.0f} rad/s (line {lin[k]:.0f}, true {nofw[k]:.0f}): the we L i drop is missing")
check("the R-only DC line misses the inductive drop", err.max() > 0.3 * nofw[0])
done()
