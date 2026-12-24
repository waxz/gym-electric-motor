"""Chapter 13: actuator types in robots. Direct drive, quasi-direct drive (QDD), harmonic drive and series-elastic
(SEA) joints built for about the same peak torque: what each looks like from the joint, and an impact test.
The parameter values are illustrative (typical orders of magnitude), not measured products."""
import numpy as np

from common import check, done, header

types = {
    #            N,   Jr (kg m^2), motor Km (N m/sqrt W), gear Coulomb (N m, joint), spring k (N m/rad) or None
    "direct drive": (1, 2.0e-3, 1.20, 0.05, None),
    "QDD 9:1": (9, 1.0e-4, 0.20, 0.4, None),
    "harmonic 100:1": (100, 1.0e-5, 0.05, 3.0, None),
    "SEA 50:1 + spring": (50, 1.2e-5, 0.06, 2.0, 1200.0),
}
header("seen from the joint")
J_imp = 2.0 * 0.3**2          # the impact test's leg segment about the joint, kg m^2
print(f"  {'type':18} {'armature':>10} {'back-drive':>11} {'(N Km)^2':>10} {'armature / leg (0.18)':>22}")
rows = {}
for name, (N, Jr, Km, fc, k) in types.items():
    arm = N**2 * Jr
    eff = (N * Km) ** 2                 # (N m)^2 per W at the joint: torque^2 per copper watt
    rows[name] = (arm, fc, eff)
    print(f"  {name:18} {arm:8.4f}   {fc:7.2f} N m {eff:8.1f}  {arm/J_imp:16.2f}")
check("the gear ratio trades armature (N^2) for torque per watt (N^2)",
      rows["harmonic 100:1"][0] > rows["QDD 9:1"][0] and rows["harmonic 100:1"][2] > rows["QDD 9:1"][2])

header("impact: a 2 kg leg segment lands at 1 m/s (0.3 m lever, ground 5e4 N/m)")
m_link, lever, v0, k_g = 2.0, 0.3, 1.0, 5e4


def impact(arm, k_s, dt=1e-6):
    """Joint rotation x (rad); the foot moves lever * x. Gear: armature rigidly on the joint. SEA: through a spring."""
    J_link = m_link * lever**2
    x = th_m = 0.0
    w = v0 / lever; w_m = w if k_s else 0.0
    peak = 0.0
    for _ in range(int(0.05 / dt)):
        pen = lever * x
        F = k_g * pen if pen > 0 else 0.0
        if k_s:
            ts = k_s * (th_m - x)
            w += dt * (ts - F * lever) / J_link
            w_m += dt * (-ts) / arm
            th_m += dt * w_m
        else:
            w += dt * (-F * lever) / (J_link + arm)
        x += dt * w
        peak = max(peak, F)
    return peak


F = {name: impact(rows[name][0], types[name][4]) for name in types}
for name, f in F.items():
    print(f"  {name:18} peak ground force {f:7.0f} N")
ratio = F["harmonic 100:1"] / F["direct drive"]
law = np.sqrt((J_imp + rows["harmonic 100:1"][0]) / (J_imp + rows["direct drive"][0]))
print(f"  harmonic / direct drive: {ratio:.3f}; sqrt of the effective-inertia ratio: {law:.3f}"
      f" (a rigid gear adds its armature to the impacting mass)")
check("peak force scales with sqrt(effective inertia)", abs(ratio / law - 1) < 0.02)
check("the harmonic drive's armature makes the hardest impact", F["harmonic 100:1"] == max(F.values()))
check("the spring hides the SEA's motor inertia (impact like a QDD or less)", F["SEA 50:1 + spring"] < 1.2 * F["QDD 9:1"])
done()
