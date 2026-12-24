"""Chapter 12: heat. Lumped thermal model with R(T), continuous current, peak duration, and a two-node winding."""
import numpy as np

from common import check, done, header

R0, alpha, Ta, Tmax = 0.25, 0.0039, 25.0, 120.0
Rth, C = 2.0, 60.0                        # winding-to-ambient K/W, J/K -> tau = 120 s


def one_node(I, T=2000.0, dt=0.05):
    th = Ta; t = 0.0
    while t < T:
        R = R0 * (1 + alpha * (th - Ta))
        th += dt * (I * I * R - (th - Ta) / Rth) / C
        t += dt
        if th >= Tmax:
            return t, th
    return np.inf, th


header("continuous current")
dT = Tmax - Ta
I_c = np.sqrt(dT / (Rth * R0 * (1 + alpha * dT)))
I_c_naive = np.sqrt(dT / (Rth * R0))
t_c, _ = one_node(I_c * 1.01)
print(f"  continuous current {I_c:.2f} A with R(T); {I_c_naive:.2f} A if R is taken at 25 C "
      f"(+{(I_c_naive/I_c-1)*100:.0f} %)")
check("1 % above the continuous current eventually reaches Tmax", np.isfinite(t_c))
check("ignoring R(T) overstates the continuous current by > 10 %", I_c_naive > 1.1 * I_c)

header("how long a peak lasts (from 25 C)")
for I in [20.0, 30.0, 40.0]:
    t_sim, _ = one_node(I)
    ss = I * I * R0 * Rth
    t_an = -Rth * C * np.log(1 - dT / ss)
    print(f"  {I:4.0f} A: {t_sim:6.1f} s (constant-R formula {t_an:6.1f} s)")
check("the constant-R formula is optimistic (R rises with T)", one_node(40.0)[0] < -Rth * C * np.log(1 - dT / (1600 * R0 * Rth)))

header("two nodes: the winding heats before the housing")
Cw, Rwh, Ch, Rha = 5.0, 0.5, 55.0, 1.5


def two_node(I, dt=0.01):
    tw = th = Ta; t = 0.0
    while t < 2000:
        R = R0 * (1 + alpha * (tw - Ta))
        q = (tw - th) / Rwh
        tw += dt * (I * I * R - q) / Cw
        th += dt * (q - (th - Ta) / Rha) / Ch
        t += dt
        if tw >= Tmax:
            return t
    return np.inf


t1, t2 = one_node(40.0)[0], two_node(40.0)
print(f"  40 A: one node reaches {Tmax:.0f} C after {t1:.1f} s, the two-node winding after {t2:.1f} s")
check("a one-node model overestimates peak duration several times", t1 > 3 * t2)
done()
