"""Chapter 6: inverters. Sine PWM vs space-vector PWM (min-max injection), and what one PWM period averages to."""
import numpy as np

from common import check, done, header

Vdc = 48.0
th = np.linspace(0, 2 * np.pi, 3601)


def duties(Vamp, inject):
    v = np.stack([Vamp * np.cos(th - k * 2 * np.pi / 3) for k in range(3)])
    if inject:
        v = v - 0.5 * (v.max(0) + v.min(0))           # min-max zero-sequence injection = SVPWM
    return 0.5 + v / Vdc, v


def max_linear(inject):
    lo, hi = 0.0, Vdc
    for _ in range(60):
        m = 0.5 * (lo + hi)
        d, _ = duties(m, inject)
        lo, hi = (m, hi) if (d.min() >= 0 and d.max() <= 1) else (lo, m)
    return lo


header("linear range")
spwm, svpwm = max_linear(False), max_linear(True)
print(f"  max phase voltage amplitude: sine PWM {spwm:.2f} V = Vdc/2, SVPWM {svpwm:.2f} V = Vdc/sqrt(3) "
      f"(+{(svpwm/spwm-1)*100:.1f} %)")
check("sine PWM reaches Vdc/2", abs(spwm - Vdc / 2) < 0.01)
check("SVPWM reaches Vdc/sqrt(3)", abs(svpwm - Vdc / np.sqrt(3)) < 0.01)

header("injection does not change line-to-line voltages")
d0, v0 = duties(20.0, False)
d1, v1 = duties(20.0, True)
check("v_a - v_b unchanged by injection", np.allclose(v0[0] - v0[1], v1[0] - v1[1]))

header("one centre-aligned PWM period averages to the reference")
v_ref = np.array([15.0, -4.0, -11.0])
v_ref = v_ref - 0.5 * (v_ref.max() + v_ref.min())
d = 0.5 + v_ref / Vdc
n = 100000
tt = (np.arange(n) + 0.5) / n
tri = 1 - np.abs(2 * tt - 1)                         # triangular carrier 0..1..0
leg = (d[:, None] > tri[None, :]).astype(float) * Vdc  # leg voltage to the negative rail
v_phase = leg - leg.mean(0)                          # phase to motor neutral
check("average phase voltage = reference within 0.01 V", np.allclose(v_phase.mean(1), v_ref - v_ref.mean(), atol=0.01))
done()
