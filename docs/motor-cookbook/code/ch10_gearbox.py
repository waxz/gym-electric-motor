"""Chapter 10: transmissions. Reflected inertia, the inertia-matching gear ratio, efficiency, and backlash."""
import numpy as np

from common import EX, check, done, header

Jr, tau_m = EX["Jr"], EX["K"] * EX["Imax"]

header("reflected inertia and the best gear ratio for acceleration")
JL = 0.02
Ns = np.linspace(1, 60, 5901)
acc = Ns * tau_m / (JL + Ns**2 * Jr)
Nstar = np.sqrt(JL / Jr)
print(f"  load {JL} kg m^2, rotor {Jr} kg m^2: best N {Ns[np.argmax(acc)]:.2f} (sqrt(JL/Jr) = {Nstar:.2f}), "
      f"where the reflected rotor inertia N^2 Jr equals the load")
for N in [6, 9, 14.1, 30, 50]:
    print(f"  N = {N:5.1f}: armature {N**2*Jr:.4f} kg m^2 ({N**2*Jr/(JL+N**2*Jr)*100:3.0f} % of the total), "
          f"load acceleration {N*tau_m/(JL+N**2*Jr):6.0f} rad/s^2")
check("load acceleration peaks at N = sqrt(JL / Jr)", abs(Ns[np.argmax(acc)] - Nstar) < 0.02)

header("efficiency and back-driving")
eta_f = 0.9
for name, eta_b in [("planetary 9:1", 0.88), ("harmonic 100:1", 0.6), ("worm 40:1", 0.0)]:
    print(f"  {name:15}: forward {eta_f:.2f}, backward {eta_b:.2f} (typical values, not measured here)"
          + ("  self-locking: not back-drivable" if eta_b == 0 else ""))

header("backlash: why load-side feedback hunts")
J1, J2, k, gap, dt = 1e-4 * 81, 0.02, 5000.0, np.radians(0.5), 2e-5


def run(feedback):
    th1 = th2 = w1 = w2 = 0.0
    target = 0.3
    out = []
    for i in range(int(2.0 / dt)):
        y, yd = (th2, w2) if feedback == "load" else (th1, w1)
        u = np.clip(40 * (target - y) - 0.8 * yd, -36, 36)
        dth = th1 - th2
        tc = k * (dth - np.sign(dth) * gap / 2) if abs(dth) > gap / 2 else 0.0
        w1 += dt * (u - tc - 0.05 * w1) / J1
        w2 += dt * (tc - 0.02 * w2) / J2
        th1 += dt * w1; th2 += dt * w2
        out.append(th2)
    tail = np.array(out[int(1.0 / dt):])
    return tail.max() - tail.min(), tail.mean() - target


amp_load, err_load = run("load")
amp_mot, err_mot = run("motor")
print(f"  gap {np.degrees(gap):.1f} deg: load-side feedback oscillates {np.degrees(amp_load):.3f} deg peak-to-peak;"
      f" motor-side feedback {np.degrees(amp_mot):.4f} deg with a static error of {np.degrees(err_mot):+.3f} deg")
check("load-side feedback around backlash hunts (limit cycle larger than a quarter of the gap)", amp_load > gap / 4)
check("motor-side feedback: the load only rattles inside the gap, >100x less than with load-side feedback",
      amp_mot < gap and abs(err_mot) <= gap / 2 + 1e-6 and amp_load > 100 * amp_mot)
done()
