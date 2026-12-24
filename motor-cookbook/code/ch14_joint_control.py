"""Chapter 14: joint control on top of FOC. (a) What a position-controlled drive looks like from outside: ideal PD
plus a delay. (b) Torque control without a torque sensor: friction is the error. (c) Impedance: friction makes a
dead band."""
import numpy as np

from common import check, done, header
from motorsim import FOCDrive, example_qdd, pd_torque

m, d = example_qdd()
J = 0.01 + d.N**2 * m.Jr
kp, kd = 100.0, 2.0
T, dt = 2.0, 5e-5                    # simulate at the PWM rate, 20 kHz
n = int(T / dt)
t = np.arange(n) * dt
ref = 0.3 * np.sin(2 * np.pi * (0.5 * t + 2.0 * t * t))        # chirp 0.5 -> 8.5 Hz


def plant_run(torque_of):
    q = qd = 0.0; out = np.zeros(n)
    for k in range(n):
        tau = torque_of(k, q, qd)
        qd += dt * (tau - 0.05 * qd) / J; q += dt * qd
        out[k] = q
    return out


header("(a) a position-controlled drive seen as 'ideal PD + delay': where the delay comes from")


def drive_run(foc, hold_every):
    drv = FOCDrive(m, d, np.float64(0.0))
    hold = {"tau": 0.0}

    def f(k, q, qd):
        if k % hold_every == 0:
            hold["tau"] = pd_torque(ref[k], 0.0, 0.0, q, qd, kp, kd)
        return float(drv.step(np.float64(hold["tau"]), np.float64(qd), dt)) if foc else hold["tau"]
    return plant_run(f)


def best_delay(q_true):
    best = None
    for lag in range(0, 31):
        buf = [0.0] * (lag + 1)

        def delayed(k, q, qd, buf=buf):
            buf.append(pd_torque(ref[k], 0.0, 0.0, q, qd, kp, kd)); return buf.pop(0)
        e = np.degrees(np.sqrt(np.mean((plant_run(delayed) - q_true) ** 2)))
        if best is None or e < best[1]:
            best = (lag * dt, e)
    return best


cases = {"FOC + PD at 1 kHz": (True, 20), "FOC only (PD at 20 kHz)": (True, 1), "PD at 1 kHz only (ideal torque)": (False, 20)}
D = {}
for name, (foc, h) in cases.items():
    D[name] = best_delay(drive_run(foc, h))
    print(f"  {name:32}: equivalent delay {D[name][0]*1e3:.2f} ms (fit RMSE {D[name][1]:.3f} deg)")
print("  (resolution 0.05 ms, the simulation step)")
check("the drive looks like ideal PD with a sub-millisecond delay", D["FOC + PD at 1 kHz"][0] <= 1e-3)
check("ideal PD + that delay reproduces it within 0.1 deg", D["FOC + PD at 1 kHz"][1] < 0.1)
check("the current loop alone already shows as a delay", D["FOC only (PD at 20 kHz)"][0] > 0)
check("the delays add up: FOC + 1 kHz sampling ~ FOC alone + sampling alone",
      abs(D["FOC + PD at 1 kHz"][0] - D["FOC only (PD at 20 kHz)"][0] - D["PD at 1 kHz only (ideal torque)"][0]) <= 1e-4)

header("(b) torque control from current only (QDD, no torque sensor)")
fc, bv = 0.4, 0.02                                   # gear Coulomb (joint side) and viscous
w = 6.0 * np.sin(2 * np.pi * 1.0 * t)                # the joint is moved by the environment
tau_cmd = 5.0 * np.sin(2 * np.pi * 3.0 * t)
tau_out = tau_cmd - fc * np.sign(w) - bv * w          # what reaches the output
tau_out_c = (tau_cmd + fc * np.tanh(w / 0.05) + bv * w) - fc * np.sign(w) - bv * w
fc_hat = 0.7 * fc                                     # a friction estimate 30 % low
tau_out_w = (tau_cmd + fc_hat * np.tanh(w / 0.05) + bv * w) - fc * np.sign(w) - bv * w
e0, e1, e2 = (np.sqrt(np.mean((x - tau_cmd) ** 2)) for x in (tau_out, tau_out_c, tau_out_w))
print(f"  output torque error: {e0:.3f} N m RMS uncompensated; with friction feed-forward {e1:.3f} (true model),"
      f" {e2:.3f} (Coulomb 30 % low)")
check("friction is the torque error of a sensorless QDD; a good model removes most of it", e1 < 0.3 * e0)
check("the compensation is only as good as the friction estimate", e2 > 5 * e1)

header("(c) impedance with friction: a dead band")
for kp_i in [20.0, 100.0]:
    print(f"  kp {kp_i:5.0f} N m/rad: friction {fc} N m holds the joint anywhere within +-{np.degrees(fc/kp_i):.2f} deg")
check("dead band = fc / kp", abs(np.degrees(fc / 20.0) - 1.146) < 0.01)
done()
