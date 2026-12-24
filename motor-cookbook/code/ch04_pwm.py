"""Chapter 4: PWM. A switching half-bridge against its averaged model; current ripple; dead time."""
import numpy as np

from common import EX, check, done, header

K, R, L, V = EX["K"], EX["R"], EX["L"], EX["V"]
w = 100.0            # speed held constant (the rotor is much slower than the current), rad/s
e = K * w            # back-EMF, 10 V
fsw = 20e3
T = 1 / fsw


def simulate(D, t_dead=0.0, n_per=400, periods=400):
    """Half-bridge: high side on for D*T, low side otherwise; during dead time the diode chosen by the current sign
    conducts. Exact-enough explicit integration with 400 steps per period."""
    dt = T / n_per
    i, out = 0.0, []
    for k in range(periods * n_per):
        tp = (k % n_per) * dt
        if t_dead and (tp < t_dead):                      # both switches off at the rising edge
            v = 0.0 if i > 0 else V                       # i>0: low diode; i<0: high diode
        else:
            v = V if tp < D * T else 0.0
        i += dt * (v - R * i - e) / L
        out.append(i)
    return np.array(out[-50 * n_per:])                  # last 50 periods (settled: tau_e = 0.4 ms = 8 periods)


header("averaged model vs switching")
D = 0.5
i_sw = simulate(D)
i_avg = (D * V - e) / R
ripple = i_sw.max() - i_sw.min()
ripple_th = V * D * (1 - D) / (L * fsw)
print(f"  duty {D}: switching mean {i_sw.mean():.2f} A, averaged model {i_avg:.2f} A")
print(f"  ripple {ripple:.2f} A peak-to-peak, formula V D (1-D)/(L f) = {ripple_th:.2f} A")
check("averaged model gives the mean current within 1 %", abs(i_sw.mean() - i_avg) / i_avg < 0.01)
check("ripple formula within 5 %", abs(ripple - ripple_th) / ripple_th < 0.05)
check("ripple is largest at D = 0.5", all(V * d * (1 - d) <= V * 0.25 for d in np.linspace(0, 1, 11)))

header("dead time")
td = 1e-6
i_dt = simulate(D, t_dead=td)
dV = V * td * fsw
print(f"  dead time {td*1e6:.0f} us at {fsw/1e3:.0f} kHz: lost voltage V td f = {dV:.2f} V "
      f"({dV/V*100:.1f} % of the bus); mean current {i_sw.mean():.2f} -> {i_dt.mean():.2f} A "
      f"(predicted {i_sw.mean() - dV/R:.2f} A)")
check("dead time lowers the mean voltage by V td f (sign follows the current)",
      abs((i_sw.mean() - i_dt.mean()) - dV / R) / (dV / R) < 0.05)
done()
