"""Chapter 5: brushless motors in three phases and in dq. Clarke/Park, and the same motor simulated both ways."""
import numpy as np
from scipy.integrate import solve_ivp

from common import check, done, header

# GEM's default PMSM (gym-electric-motor), made surface-mounted (Ld = Lq) so that the abc model is simple.
p, Rs, Ls, psi, J = 3, 18e-3, 0.8e-3, 66e-3, 0.03883
b = 0.01


def clarke(abc):          # amplitude-invariant
    a, bb, c = abc
    return np.array([(2 * a - bb - c) / 3, (bb - c) / np.sqrt(3)])


def park(ab, th):
    c, s = np.cos(th), np.sin(th)
    return np.array([c * ab[0] + s * ab[1], -s * ab[0] + c * ab[1]])


def inv_park(dq, th):
    c, s = np.cos(th), np.sin(th)
    return np.array([c * dq[0] - s * dq[1], s * dq[0] + c * dq[1]])


def inv_clarke(ab):
    return np.array([ab[0], -ab[0] / 2 + np.sqrt(3) / 2 * ab[1], -ab[0] / 2 - np.sqrt(3) / 2 * ab[1]])


header("transforms")
rng = np.random.default_rng(0)
dq = rng.normal(size=2); th = 1.234
abc = inv_clarke(inv_park(dq, th))
check("Park(Clarke(inv(...))) is the identity", np.allclose(park(clarke(abc), th), dq))
check("balanced phases sum to zero", abs(abc.sum()) < 1e-12)

v_dq_cmd = np.array([-5.0, 20.0])          # constant dq voltage command, V
T_end = 0.05


def f_dq(t, x):
    i_d, i_q, w, th = x
    we = p * w
    di_d = (v_dq_cmd[0] - Rs * i_d + we * Ls * i_q) / Ls
    di_q = (v_dq_cmd[1] - Rs * i_q - we * (Ls * i_d + psi)) / Ls
    tau = 1.5 * p * psi * i_q
    return [di_d, di_q, (tau - b * w) / J, w]


def f_abc(t, x):
    i_abc, w, th = x[:3], x[3], x[4]
    the = p * th
    v_abc = inv_clarke(inv_park(v_dq_cmd, the))
    e_abc = -p * w * psi * np.array([np.sin(the - k * 2 * np.pi / 3) for k in range(3)])   # d(psi cos)/dt
    di = (v_abc - Rs * i_abc - e_abc) / Ls
    tau = float(np.dot(e_abc, i_abc) / w) if abs(w) > 1e-9 else 1.5 * p * psi * park(clarke(i_abc), the)[1]
    return [*di, (tau - b * w) / J, w]


kw = dict(rtol=1e-8, atol=1e-8, max_step=2e-5, method="RK45")
s1 = solve_ivp(f_dq, (0, T_end), [0, 0, 0, 0], **kw)
s2 = solve_ivp(f_abc, (0, T_end), [0, 0, 0, 0, 0], **kw)
i_dq_end = park(clarke(s2.y[:3, -1]), p * s2.y[4, -1])
print(f"  dq model:  w = {s1.y[2,-1]:.3f} rad/s, i_d = {s1.y[0,-1]:.3f}, i_q = {s1.y[1,-1]:.3f} A")
print(f"  abc model: w = {s2.y[3,-1]:.3f} rad/s, i_d = {i_dq_end[0]:.3f}, i_q = {i_dq_end[1]:.3f} A")
print(f"  the abc model needs the rotor angle in every voltage and EMF term; the dq model's currents are DC "
      f"in steady state, which is why controllers and fast simulators use dq")
check("abc and dq give the same speed", abs(s1.y[2, -1] - s2.y[3, -1]) < 1e-3 * abs(s1.y[2, -1]))
check("abc and dq give the same dq currents", np.allclose(i_dq_end, s1.y[:2, -1], atol=1e-2))

header("salient motor: reluctance torque")
Ld, Lq = 0.37e-3, 1.2e-3      # GEM's default PMSM really has Ld < Lq (interior magnets)
I = 200.0
ang = np.linspace(0, np.pi / 2, 9001)
id_, iq_ = -I * np.sin(ang), I * np.cos(ang)
tau = 1.5 * p * (psi * iq_ + (Ld - Lq) * id_ * iq_)
k = np.argmax(tau)
print(f"  at |i| = {I:.0f} A: i_d = 0 gives {tau[0]:.1f} N m; best angle {np.degrees(ang[k]):.1f} deg gives "
      f"{tau[k]:.1f} N m (+{(tau[k]/tau[0]-1)*100:.1f} %): maximum torque per ampere (MTPA)")
check("negative i_d adds torque when Ld < Lq", tau[k] > tau[0] * 1.05)
done()
