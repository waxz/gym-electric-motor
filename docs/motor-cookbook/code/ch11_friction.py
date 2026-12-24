"""Chapter 11: friction and compliance. Stribeck/LuGre, identification from constant-speed runs, the smooth-sign
trap, and the series-elastic actuator (with the ANYdrive values this project identified)."""
import json
import os

import numpy as np
from scipy.optimize import least_squares

from common import check, done, header

fc, fs_, vs, b = 1.0, 1.5, 0.05, 0.3          # Coulomb, static, Stribeck speed, viscous (joint side)


def stribeck(v):
    return np.sign(v) * (fc + (fs_ - fc) * np.exp(-(v / vs) ** 2)) + b * v


header("LuGre: steady state equals the Stribeck curve")
s0, s1 = 1e4, 100.0


def lugre_ss(v, T=0.5, dt=1e-5):
    z = 0.0
    for _ in range(int(T / dt)):
        g = (fc + (fs_ - fc) * np.exp(-(v / vs) ** 2)) / s0
        zd = v - abs(v) * z / g
        z += dt * zd
    return s0 * z + s1 * zd + b * v


worst = max(abs(lugre_ss(v) - stribeck(v)) for v in [0.02, 0.1, 0.5, 2.0])
check("LuGre at constant speed = Stribeck + viscous", worst < 1e-3, f"{worst:.1e} N m")

header("identification from constant-speed runs")
rng = np.random.default_rng(0)
v = np.concatenate([-np.geomspace(0.01, 3, 15), np.geomspace(0.01, 3, 15)])
y = stribeck(v) + rng.normal(0, 0.02, v.size)
fit = least_squares(lambda p: np.sign(v) * (p[0] + (p[1] - p[0]) * np.exp(-(v / p[2]) ** 2)) + p[3] * v - y,
                    [0.5, 0.5, 0.1, 0.1], bounds=([0, 0, 1e-3, 0], [10, 10, 1, 10]))
print(f"  true fc {fc}, fs {fs_}, vs {vs}, b {b}; fitted " + ", ".join(f"{x:.3f}" for x in fit.x))
check("all four friction values recovered within 10 %", np.all(np.abs(fit.x / [fc, fs_, vs, b] - 1) < 0.1))
lin = np.polyfit(np.abs(v[np.abs(v) > 0.3]), np.abs(y[np.abs(v) > 0.3]), 1)
print(f"  Coulomb + viscous fitted only above 0.3 rad/s: fc {lin[1]:.3f}, b {lin[0]:.3f} (misses the static peak)")

header("the smooth-sign trap: fc tanh(v / eps)")
for eps in [0.05, 0.01]:
    print(f"  eps = {eps}: at 0.05 rad/s only {np.tanh(0.05/eps)*100:.0f} % of Coulomb friction; at 0.01 rad/s "
          f"{np.tanh(0.01/eps)*100:.0f} %")
check("eps = 0.05 rad/s hides a quarter of the friction at 0.05 rad/s", np.tanh(1.0) < 0.77)

header("series-elastic actuator: the spring sets a mode")
from paths import data_path  # noqa: E402
path = data_path("anydrive/sea_params_anydrive_grandtour.json")
if os.path.exists(path):
    p = json.load(open(path))
    for name, k, J in zip(["HAA", "HFE", "KFE"], p["k"], p["J"]):
        f = np.sqrt(k / J) / (2 * np.pi)
        print(f"  ANYdrive {name} (fitted on GrandTour data): k {k:.0f} N m/rad, motor side J {J:.4f} kg m^2 -> "
              f"locked-output mode {f:.1f} Hz")
    check("the identified SEA modes lie at 15-30 Hz, within reach of a 400 Hz controller and a 2.5 ms simulator",
          all(15 < np.sqrt(k / J) / (2 * np.pi) < 30 for k, J in zip(p["k"], p["J"])))
else:
    print("  (project file not found; skipped)")
done()
