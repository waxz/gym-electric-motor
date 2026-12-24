"""Chapter 16: electromagnetic design by scaling. Torque from air-gap shear stress, Km with radius and length,
rotor inertia, and pole count against electrical frequency."""
import numpy as np

from common import check, done, header

header("torque from air-gap shear stress: T = 2 pi r^2 L sigma")
for sigma in [10e3, 20e3, 40e3]:
    r, L = 0.04, 0.02
    print(f"  sigma {sigma/1e3:4.0f} kPa, r {r*100:.0f} cm, L {L*100:.0f} cm: T = {2*np.pi*r*r*L*sigma:5.2f} N m")
check("20 kPa on a 4 cm x 2 cm rotor gives the example motor's 4 N m", abs(2 * np.pi * 0.04**2 * 0.02 * 20e3 - 4.0) < 0.05)

header("Km scaling with fixed slot depth h and flux density B")


def km_sq(r, L, h, B=1.0, rho=1.7e-8):
    """T = B A r * 2 pi r L (A: linear current density); copper loss P = rho (A/h)^2 * 2 pi r h L."""
    A = 1.0
    T = B * A * r * 2 * np.pi * r * L
    P = rho * (A / h) ** 2 * 2 * np.pi * r * h * L
    return T * T / P


base = km_sq(0.04, 0.02, 0.008)
print(f"  Km^2 ~ B^2 r^3 L h: doubling r -> Km x{np.sqrt(km_sq(0.08,0.02,0.008)/base):.2f}, doubling L -> "
      f"x{np.sqrt(km_sq(0.04,0.04,0.008)/base):.2f}, doubling h -> x{np.sqrt(km_sq(0.04,0.02,0.016)/base):.2f}")
check("Km grows as r^1.5 but only L^0.5", abs(np.sqrt(km_sq(0.08, 0.02, 0.008) / base) - 2**1.5) < 1e-9
      and abs(np.sqrt(km_sq(0.04, 0.04, 0.008) / base) - 2**0.5) < 1e-9)
print("  same copper mass: a short, wide (pancake) motor beats a long thin one; rotor inertia of a thin ring grows"
      " as r^3, which the gear ratio then multiplies by N^2")

header("pole pairs and electrical frequency")
w_max = 400.0                     # rad/s, motor
for p in [4, 7, 14, 21]:
    fe = p * w_max / (2 * np.pi)
    print(f"  p = {p:2d}: electrical frequency {fe:6.0f} Hz at {w_max:.0f} rad/s; PWM periods per electrical cycle "
          f"at 20 kHz: {20e3/fe:5.1f}")
check("21 pole pairs at 400 rad/s leaves fewer than 20 PWM periods per cycle", 20e3 / (21 * w_max / (2 * np.pi)) < 20)
done()
