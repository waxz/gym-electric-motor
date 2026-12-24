"""Chapter 19: identifying an actuator from encoder data only (the PACE idea on one joint).
'Real' data: the FOC drive of chapter 17 with gear friction, on a hung leg. Model: ideal PD + armature, viscous,
Coulomb friction and a delay. What is identifiable, and the delay-armature trade."""
import numpy as np
from scipy.optimize import least_squares

from common import check, done, header
from motorsim import FOCDrive, example_qdd, pd_torque

m, d = example_qdd()
J_link, mgl, dt = 0.01, 2.94, 1e-3
true = dict(arm=d.N**2 * m.Jr, b=0.15, fc=0.6)
kp, kd = 60.0, 1.5
rng = np.random.default_rng(0)
noise = np.radians(0.005)        # encoder-level noise (a 14-bit motor encoder through 9:1 is 0.0024 deg/count)


def chirp(T, f0, f1, A=0.4):
    t = np.arange(int(T / dt)) * dt
    return A * np.sin(2 * np.pi * (f0 * t + 0.5 * (f1 - f0) / T * t * t))


def real(ref):
    drv = FOCDrive(m, d, np.float64(0.0))
    q = qd = 0.0; out = np.zeros(len(ref)); buf = [0.0] * 2          # 2 ms of communication delay
    for k in range(len(ref)):
        buf.append(pd_torque(ref[k], 0.0, 0.0, q, qd, kp, kd)); tau_ref = buf.pop(0)
        tau = float(drv.step(np.float64(tau_ref), np.float64(qd), dt))
        tau -= true["fc"] * np.tanh(qd / 0.02) + true["b"] * qd
        qd += dt * (tau - mgl * np.sin(q)) / (J_link + true["arm"]); q += dt * qd
        out[k] = q
    return out + rng.normal(0, noise, len(ref))


def model(ref, arm, b, fc, lag):
    q = qd = 0.0; out = np.zeros(len(ref)); buf = [0.0] * lag
    for k in range(len(ref)):
        buf.append(pd_torque(ref[k], 0.0, 0.0, q, qd, kp, kd)); tau = buf.pop(0)
        tau = np.clip(tau, -36, 36) - fc * np.tanh(qd / 0.02) - b * qd
        qd += dt * (tau - mgl * np.sin(q)) / (J_link + arm); q += dt * qd
        out[k] = q
    return out


def fit(ref, y, lags=range(0, 6)):
    prof = []
    for lag in lags:
        r = least_squares(lambda p: model(ref, *p, lag) - y, [0.005, 0.05, 0.2], bounds=([0, 0, 0], [0.1, 2, 5]),
                          diff_step=1e-3)
        prof.append((lag, np.degrees(np.sqrt(np.mean(r.fun**2))), *r.x))
    return prof


for name, ref in [("rich chirp 0.2-8 Hz", chirp(6.0, 0.2, 8.0)), ("slow chirp 0.1-1 Hz", chirp(6.0, 0.1, 1.0))]:
    header(name)
    y = real(ref)
    prof = fit(ref, y)
    print(f"  true: armature {true['arm']:.4f}, damping {true['b']:.3f}, Coulomb {true['fc']:.3f};"
          f" true delay 2 ms communication + ~0.5 ms drive; noise {np.degrees(noise):.3f} deg")
    for lag, e, a, b_, f in prof:
        print(f"  lag {lag} ms: RMSE {e:.4f} deg | armature {a:.4f}, damping {b_:.3f}, Coulomb {f:.3f}")
    best = min(prof, key=lambda r: r[1])
    second = sorted(prof, key=lambda r: r[1])[1]
    if name.startswith("rich"):
        rich = best
        check("rich excitation: the best lag is 2-3 ms (2 ms + the drive's ~0.5 ms)", best[0] in (2, 3))
        check("rich excitation: the error profile rises well above the noise", second[1] - best[1] > np.degrees(noise))
        check("rich excitation: armature within 20 %", abs(best[2] / true["arm"] - 1) < 0.2, f"{best[2]:.4f}")
    else:
        slow = (best, second, prof)
        spread = max(r[2] for r in prof) - min(r[2] for r in prof)
        print(f"  armature over the lag profile ranges {spread:.4f} kg m^2 while the error changes "
              f"{max(r[1] for r in prof) - min(r[1] for r in prof):.4f} deg")
flat = sorted(r[1] for r in slow[2])
print(f"  slow: the three best lags are within {flat[2]-flat[0]:.5f} deg of each other (noise {np.degrees(noise):.3f} deg)")
check("slow excitation: neighbouring lags fit equally well (differences below the noise)",
      flat[2] - flat[0] < 0.2 * np.degrees(noise))
done()
