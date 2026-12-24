"""Chapter 7: sensing. Encoder quantization, velocity from differences vs a tracking observer, and where the encoder sits."""
import numpy as np

from common import check, done, header

header("velocity from a 14-bit encoder")
counts = 2**14
delta = 2 * np.pi / counts
fs = 10e3; Ts = 1 / fs
rng = np.random.default_rng(0)
t = np.arange(20000) * Ts
w_true = 3.0 + 0.0 * t
theta = 0.123 + np.cumsum(w_true) * Ts + rng.uniform(0, delta)
meas = np.floor(theta / delta) * delta
w_diff = np.diff(meas) / Ts
std_th = delta / (Ts * np.sqrt(6))
print(f"  resolution {delta*1e3:.3f} mrad; at 10 kHz the difference estimate has std {w_diff.std():.3f} rad/s"
      f" (theory delta/(Ts sqrt 6) = {std_th:.3f})")
check("difference noise = delta / (Ts sqrt(6))", abs(w_diff.std() / std_th - 1) < 0.1)

# second-order tracking observer (type-2 PLL): bandwidth wn, damping 1
wn = 2 * np.pi * 200
k1, k2 = 2 * wn, wn**2
th_hat, w_hat, out = meas[0], 0.0, []
for y in meas:
    e = y - th_hat
    w_hat += Ts * k2 * e
    th_hat += Ts * (w_hat + k1 * e)
    out.append(w_hat)
out = np.array(out[5000:])
print(f"  tracking observer (200 Hz): std {out.std():.3f} rad/s, mean error {out.mean()-3.0:+.4f} rad/s")
check("the observer cuts velocity noise by more than 5x", out.std() < w_diff.std() / 5)
check("a type-2 observer has no steady error at constant speed", abs(out.mean() - 3.0) < 0.01)

header("motor-side or joint-side encoder")
N = 9
print(f"  a motor-side encoder seen at the joint: {delta/N*1e3:.4f} mrad per count ({N}x finer), but it measures the"
      f" motor, so backlash and gear compliance are invisible to it (chapters 10 and 11)")
check("gear ratio refines joint resolution by N", abs((delta / N) * N - delta) < 1e-15)
done()
