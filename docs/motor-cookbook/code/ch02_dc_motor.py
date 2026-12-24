"""Chapter 2: the DC motor. Time constants, torque-speed line, maximum power and maximum efficiency."""
import numpy as np
from scipy.integrate import solve_ivp

from common import EX, check, done, header

K, R, L, J, V = EX["K"], EX["R"], EX["L"], EX["Jr"], EX["V"]
b = 1e-5  # viscous drag, N m s/rad

header("time constants")
te, tm = L / R, J * R / K**2
A = np.array([[-R / L, -K / L], [K / J, -b / J]])  # x = [i, w]
poles = np.linalg.eigvals(A)
print(f"  electrical tau_e = L/R = {te*1e3:.3f} ms, mechanical tau_m = J R/K^2 = {tm*1e3:.3f} ms")
print(f"  exact poles {np.sort(poles.real)} 1/s -> time constants {np.sort(-1/poles.real)*1e3} ms")
check("tau_e << tau_m, so the poles are close to -1/tau_e and -1/tau_m", te / tm < 0.2,
      f"tau_e/tau_m = {te/tm:.2f}")

header("step of 48 V from rest, no current limit")
f = lambda t, x: A @ x + np.array([V / L, 0.0])
sol = solve_ivp(f, (0, 0.03), [0, 0], max_step=1e-5, rtol=1e-9, atol=1e-9)
i, w = sol.y
w_ss = V * K / (K**2 + R * b)
t63 = sol.t[np.argmax(w >= 0.632 * w_ss)]
print(f"  no-load speed {w[-1]:.1f} rad/s (theory {w_ss:.1f}; ideal V/K = {V/K:.0f}),"
      f" peak current {i.max():.0f} A (stall current V/R = {V/R:.0f} A), t63 = {t63*1e3:.2f} ms")
check("steady speed = V K / (K^2 + R b)", abs(w[-1] - w_ss) / w_ss < 1e-3)
check("63 % rise time is close to tau_m + tau_e", abs(t63 - (tm + te)) / (tm + te) < 0.15,
      f"{t63*1e3:.2f} vs {(tm+te)*1e3:.2f} ms")
check("peak current reaches most of the stall current (why drives need a current limit)", i.max() > 0.6 * V / R)

header("torque-speed line, power and efficiency (steady state)")
i0 = 0.5                       # no-load current from friction: tau_f = K i0
tau_f = K * i0
w0 = (V - R * i0) / K          # no-load speed with friction
ws = np.linspace(0, w0, 20001)
i_ss = (V - K * ws) / R
tau_out = K * i_ss - tau_f
P_out = tau_out * ws
eta = P_out / (V * i_ss)
k_p, k_e = np.argmax(P_out), np.argmax(eta)
P_max_theory = (V - R * i0) ** 2 / (4 * R)
i_stall = V / R
eta_theory = (1 - np.sqrt(i0 / i_stall)) ** 2
print(f"  stall torque {K*V/R:.1f} N m, no-load speed {w0:.1f} rad/s")
print(f"  max power {P_out[k_p]:.0f} W at {ws[k_p]/w0:.3f} of no-load speed (theory {P_max_theory:.0f} W at 0.5)")
print(f"  max efficiency {eta[k_e]*100:.1f} % at {ws[k_e]/w0:.3f} of no-load speed (theory {eta_theory*100:.1f} %)")
check("maximum power at half the no-load speed", abs(ws[k_p] / w0 - 0.5) < 1e-3)
check("maximum power = (V - R i0)^2 / (4R)", abs(P_out[k_p] - P_max_theory) / P_max_theory < 1e-4)
check("maximum efficiency = (1 - sqrt(i0/i_stall))^2", abs(eta[k_e] - eta_theory) < 1e-3)
check("maximum efficiency is near no-load, far from maximum power", ws[k_e] / w0 > 0.85)
done()
