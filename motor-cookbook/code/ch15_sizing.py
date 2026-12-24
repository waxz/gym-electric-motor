"""Chapter 15: sizing a motor and gear for a joint task. RMS (thermal), peak (current) and voltage (speed) limits,
and the gear ratio that minimises heat."""
import numpy as np

from common import EX, check, done, header

K, R, Jr, V, Imax = EX["K"], EX["R"], EX["Jr"], EX["V"], EX["Imax"]
I_cont = 11.77                              # chapter 12, with R(T)
t = np.linspace(0, 1, 4001)
# a knee-like task: 2 Hz swing of 0.6 rad, with gravity of a 2 kg segment at 0.15 m and a 0.5 s stance load
q = 0.6 * np.sin(2 * np.pi * 2 * t)
qd = np.gradient(q, t); qdd = np.gradient(qd, t)
JL = 0.05
tau_L = JL * qdd + 2.94 * np.sin(q) + 15.0 * (t < 0.5)
print(f"  task: peak joint torque {np.abs(tau_L).max():.1f} N m, RMS {np.sqrt(np.mean(tau_L**2)):.1f} N m, "
      f"peak speed {np.abs(qd).max():.1f} rad/s")

header("sweep the gear ratio")
rows = []
for N in np.arange(3, 151):
    tau_m = tau_L / N + N * Jr * qdd            # the motor also accelerates its own rotor
    i = tau_m / K
    w = N * qd
    v_need = np.max(np.abs(R * i + K * w))
    i_rms, i_pk = np.sqrt(np.mean(i**2)), np.abs(i).max()
    ok = v_need <= V and i_pk <= Imax and i_rms <= I_cont
    rows.append((N, i_rms, i_pk, v_need, ok, i_rms**2 * R))
rows = np.array(rows, dtype=float)
feas = rows[rows[:, 4] > 0]
best = feas[np.argmin(feas[:, 5])]
for N in sorted({4, 8, int(feas[0, 0]), int(best[0]), int(feas[-1, 0]), 150}):
    r = rows[rows[:, 0] == N][0]
    print(f"  N {int(r[0]):3d}: RMS {r[1]:6.2f} A, peak {r[2]:6.1f} A, voltage {r[3]:6.1f} V, copper {r[5]:6.1f} W"
          f"  {'ok' if r[4] else 'NOT FEASIBLE'}")
print(f"  feasible gear ratios {int(feas[0,0])}-{int(feas[-1,0])}; least heat at N = {int(best[0])}")
check("too low a ratio fails on current, too high fails on voltage",
      not rows[0, 4] and not rows[-1, 4] and rows[0, 2] > Imax and rows[-1, 3] > V)
check("the heat optimum lies strictly inside the feasible range", feas[0, 0] < best[0] < feas[-1, 0])
done()
