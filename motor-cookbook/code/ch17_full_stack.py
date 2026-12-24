"""Chapter 17: how much motor to simulate. One QDD joint (BLDC + FOC + 9:1 gear + link) at six fidelity levels,
scored against a tightly coupled reference (mechanics integrated at the 20 kHz PWM rate)."""
import time

import numpy as np

from common import check, done, header
from motorsim import FOCDrive, example_qdd, foc_envelope_clip, linear_dc_clip, pd_torque

m, d = example_qdd()
JL, mgl, b_j = 0.01, 2.94, 0.05                   # link inertia, gravity torque scale, joint damping
J = JL + d.N**2 * m.Jr                             # + reflected rotor inertia (armature)
kp, kd = 100.0, 2.0
tau_max = d.N * m.Kt * d.Imax
w_nl = d.Vmax / (m.p * m.psi) / d.N                # no-load joint speed
stall = d.N * m.Kt * d.Vmax / m.Rs                 # electrical stall torque (what a datasheet line gives)
print(f"  joint: peak torque {tau_max:.1f} N m, no-load speed {w_nl:.1f} rad/s, electrical stall {stall:.0f} N m,"
      f" armature N^2 Jr = {d.N**2*m.Jr:.4f} of total {J:.4f} kg m^2")


def chirp(t, T, f0=0.5, f1=10.0, A=0.8):
    k = (f1 - f0) / T
    return A * np.sin(2 * np.pi * (f0 * t + 0.5 * k * t * t))


TASKS = {  # name: (reference q*(t), kp, kd, duration)
    "chirp 0.5-10 Hz, 0.8 rad": (lambda t: chirp(t, 3.0), 300.0, 5.0, 3.0),
    "fast step 1.5 rad": (lambda t: 1.5 * (t > 0.05), 400.0, 3.0, 0.6),
}


def run(level, task, dt=1e-3):
    ref, kp, kd, T = TASKS[task]
    n = int(round(T / dt))
    q = qd = 0.0
    drive = FOCDrive(m, d, np.zeros(())) if level in ("L3", "L4") else None
    qs, taus, sat = np.zeros(n), np.zeros(n), 0.0
    t0 = time.perf_counter()
    for k in range(n):
        tau_ref = pd_torque(ref(k * dt), 0.0, 0.0, q, qd, kp, kd)
        if level == "L0":
            tau = tau_ref
        elif level == "L1":
            tau = np.clip(tau_ref, -tau_max, tau_max)
        elif level == "L2":
            tau = linear_dc_clip(tau_ref, qd, stall, w_nl, tau_max)
        elif level == "L2b":
            tau = foc_envelope_clip(tau_ref, qd, m, d)
        else:
            tau = float(drive.step(np.float64(tau_ref), np.float64(qd), dt))
            sat += float(drive.saturated)
        qdd = (tau - mgl * np.sin(q) - b_j * qd) / J
        qd += dt * qdd                                       # semi-implicit Euler (MuJoCo-like)
        q += dt * qd
        qs[k], taus[k] = q, tau
    return qs, taus, (time.perf_counter() - t0) / T, sat / n


names = {"L0": "ideal PD torque", "L1": "PD + constant torque limit", "L2": "PD + linear DC clip (Isaac DCMotor)",
         "L2b": "PD + quasi-static FOC envelope", "L3": "FOC drive at 20 kHz (reference)"}
R = {}
for task in TASKS:
    header(f"{task}: models against the full FOC drive, all at 1 kHz physics")
    q3, tau3, el3, sat3 = run("L3", task)
    print(f"  voltage-limited for {sat3*100:.1f} % of the time; peak speed {np.abs(np.diff(q3)).max()*1e3:.1f} rad/s")
    print(f"  {'level':5} {'model':38} {'angle RMSE':>11} {'max angle err':>14} {'torque RMSE':>12} {'cost':>9}")
    for lv in ["L0", "L1", "L2", "L2b", "L3"]:
        q, tau, el, _ = run(lv, task)
        e = np.degrees(np.sqrt(np.mean((q - q3) ** 2))); emax = np.degrees(np.abs(q - q3).max())
        et = np.sqrt(np.mean((tau - tau3) ** 2))
        R[(task, lv)] = e
        print(f"  {lv:5} {names[lv]:38} {e:7.3f} deg {emax:10.3f} deg {et:8.2f} N m {el*1e3:6.1f} ms/s")
    q4, _, el4, _ = run("L4", task, dt=1.0 / d.f_pwm)
    e4 = np.degrees(np.sqrt(np.mean((q4[19::20] - q3) ** 2)))
    q0f, _, _, _ = run("L0", task, dt=1.0 / d.f_pwm)
    q0, _, _, _ = run("L0", task)
    e0 = np.degrees(np.sqrt(np.mean((q0f[19::20] - q0) ** 2)))
    R[(task, "L4")], R[(task, "int")] = e4, e0
    print(f"  L4 (mechanics also at 20 kHz) vs L3: {e4:.3f} deg; the same change for the ideal model: {e0:.3f} deg"
          f"  -> this part is the 1 kHz integrator, not the motor")

c, s_ = list(TASKS)
check("chirp: only the torque limit binds, so every limited model gives the same motion (< 0.05 deg)",
      max(R[(c, lv)] for lv in ["L1", "L2", "L2b"]) < 0.05)
check("chirp: ideal torque (no limit) is wrong by more than 1 deg at the peaks", R[(c, "L0")] > 0.1)
check("fast step: ideal torque is the worst model", R[(s_, "L0")] == max(R[(s_, lv)] for lv in ["L0", "L1", "L2", "L2b"]))
check("fast step: the quasi-static FOC envelope beats the linear DC clip", R[(s_, "L2b")] < R[(s_, "L2")])
check("fast step: the envelope is within 0.2 deg RMS of the full FOC drive", R[(s_, "L2b")] < 0.2,
      f"{R[(s_, 'L2b')]:.3f} deg")
check("explicit coupling (motor speed frozen for 1 ms) costs no more than the integrator itself",
      all(R[(t, "L4")] <= 1.2 * R[(t, "int")] + 0.02 for t in TASKS))


header("torque at a held speed (torque control, 30 ms to settle)")
print(f"  {'speed':>8} {'FOC drive':>10} {'FOC envelope':>13} {'linear DC':>10} {'const':>7}   (request 36 N m)")
errs_lin, errs_env = [], []
for w in [0.0, 20.0, 30.0, 36.0, 40.0, 44.0]:
    drv = FOCDrive(m, d, np.zeros(()))
    for _ in range(30):
        tau = float(drv.step(np.float64(36.0), np.float64(w), 1e-3))
    env = float(foc_envelope_clip(36.0, w, m, d))
    lin = float(linear_dc_clip(36.0, w, stall, w_nl, tau_max))
    errs_lin.append(abs(lin - tau)); errs_env.append(abs(env - tau))
    print(f"  {w:5.0f} rad/s {tau:9.2f} {env:12.2f} {lin:10.2f} {min(36.0, tau_max):7.1f}")
check("the envelope predicts the FOC drive's steady torque within 0.1 N m (d-axis priority)", max(errs_env) < 0.1,
      f"{max(errs_env):.3f}")
d.saturation = "scale"
drv = FOCDrive(m, d, np.zeros(()))
for _ in range(30):
    tau_s = float(drv.step(np.float64(36.0), np.float64(40.0), 1e-3))
d.saturation = "d_priority"
print(f"  with vector scaling instead of d-axis priority, 40 rad/s gives {tau_s:.2f} N m instead of "
      f"{float(foc_envelope_clip(36.0, 40.0, m, d)):.2f}: the saturation strategy sets the last part of the envelope")
check("vector scaling loses torque near the voltage limit", tau_s < float(foc_envelope_clip(36.0, 40.0, m, d)) - 1.0)
check("the linear DC line is off by more than 5 N m somewhere", max(errs_lin) > 5.0, f"{max(errs_lin):.1f}")

header("torque step: does the current loop matter at a 1 kHz physics step?")
drv = FOCDrive(m, d, np.zeros(()))
iq = []
for k in range(40):                                   # 40 PWM periods = 2 ms at zero speed
    drv.step(np.float64(18.0), np.float64(0.0), 1.0 / d.f_pwm)
    iq.append(float(drv.i_q))
iq = np.array(iq) / (18.0 / (d.N * m.Kt))
t90 = (np.argmax(iq >= 0.9) + 1) / d.f_pwm
print(f"  90 % rise of the current: {t90*1e3:.2f} ms (bandwidth 1 kHz -> 1/bw = {1/d.bw*1e3:.2f} ms, plus delay)")
check("the current loop settles well inside one 1 ms physics step", t90 < 0.6e-3)
done()
