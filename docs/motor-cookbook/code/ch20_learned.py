"""Chapter 20: learned actuator models vs physics, inside and outside the training data.
'Real' joint: the FOC drive (chapter 17). Learned model: a small network (random tanh features + ridge, an
actuator-net stand-in) from [PD error, speed] histories to torque. Physics model: the quasi-static FOC envelope."""
import numpy as np

from common import check, done, header
from motorsim import FOCDrive, example_qdd, foc_envelope_clip, pd_torque

m, d = example_qdd()
J, mgl, dt, H = 0.01 + d.N**2 * m.Jr, 2.94, 1e-3, 4
kp, kd = 300.0, 5.0


def record(ref):
    drv = FOCDrive(m, d, np.float64(0.0))
    q = qd = 0.0; E, W, T = [], [], []
    for r in ref:
        e = r - q
        tau = float(drv.step(np.float64(pd_torque(r, 0.0, 0.0, q, qd, kp, kd)), np.float64(qd), dt))
        E.append(e); W.append(qd); T.append(tau)
        qd += dt * (tau - mgl * np.sin(q) - 0.05 * qd) / J; q += dt * qd
    E, W, T = map(np.array, (E, W, T))
    X = np.stack([np.roll(E, k) for k in range(H)] + [np.roll(W, k) for k in range(H)], 1)[H:]
    return X, T[H:], E[H:], W[H:]


def chirp(T, f1, A, phase=0.0):
    t = np.arange(int(T / dt)) * dt
    return A * np.sin(2 * np.pi * (0.5 * t + 0.5 * (f1 - 0.5) / T * t * t) + phase)


def step(A=1.5, T=0.6):
    t = np.arange(int(T / dt)) * dt
    return A * (t > 0.05)


rng = np.random.default_rng(0)
Wf = rng.normal(0, 1, (2 * H, 400)); bf = rng.uniform(-np.pi, np.pi, 400)
scale = np.array([1.0] * H + [1 / 40] * H)


def feats(X):
    return np.tanh((X * scale) @ Wf * 0.7 + bf)


def train(sets):
    X = np.concatenate([s[0] for s in sets]); y = np.concatenate([s[1] for s in sets])
    F = feats(X)
    return np.linalg.solve(F.T @ F + 1e-3 * np.eye(F.shape[1]), F.T @ y)


def physics(X, E, W):
    return foc_envelope_clip(kp * E - kd * W, W, m, d)


def rmse(a, b):
    return float(np.sqrt(np.mean((a - b) ** 2)))


slow = [record(chirp(4.0, 4.0, 0.3, ph)) for ph in (0.0, 1.0, 2.0)]
held = record(chirp(4.0, 4.0, 0.3, 0.5))
fast = record(step())
w_slow = train(slow)
header("trained on slow chirps (0.5-4 Hz, 0.3 rad): never near the voltage limit")
print(f"  training speeds up to {max(np.abs(s[3]).max() for s in slow):.1f} rad/s; the step reaches "
      f"{np.abs(fast[3]).max():.1f} rad/s (no-load 46)")
r = {}
for name, s in [("held-out slow chirp", held), ("fast 1.5 rad step", fast)]:
    r[(name, "learned")] = rmse(feats(s[0]) @ w_slow, s[1])
    r[(name, "physics")] = rmse(physics(*s[0:1], s[2], s[3]), s[1])
    print(f"  {name:20}: learned {r[(name,'learned')]:6.2f} N m RMSE, physics {r[(name,'physics')]:6.2f} N m RMSE")
check("inside the data both are accurate (< 0.5 N m)", r[("held-out slow chirp", "learned")] < 0.5
      and r[("held-out slow chirp", "physics")] < 0.5)
check("outside the data the learned model is worse than physics by > 3x",
      r[("fast 1.5 rad step", "learned")] > 3 * r[("fast 1.5 rad step", "physics")])
header("the same network trained with fast steps in the data")
w_all = train(slow + [record(step(A)) for A in (1.0, 1.3, 1.8)])
e_all = rmse(feats(fast[0]) @ w_all, fast[1])
print(f"  fast 1.5 rad step (not in training, but its regime is): learned {e_all:.2f} N m RMSE")
check("coverage, not the network, was the problem", e_all < 0.5 * r[("fast 1.5 rad step", "learned")])
done()
