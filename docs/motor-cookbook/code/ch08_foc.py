"""Chapter 8: current control (the inner FOC loop). PI by pole-zero cancellation, the delay limit, anti-windup,
and dq decoupling at speed."""
import numpy as np

from common import check, done, header
from motorsim import Drive, FOCDrive, PMSM

m = PMSM(p=14, Rs=0.17, Ld=6e-5, Lq=6e-5, psi=0.1 / 21, Jr=1e-4)


def step_response(bw_hz, w=0.0, iq=10.0, periods=60, sat="d_priority"):
    d = Drive(bw=2 * np.pi * bw_hz, N=1.0, saturation=sat)
    drv = FOCDrive(m, d, np.float64(0.0))
    tau = iq * m.Kt
    q, dd = [], []
    for _ in range(periods):
        drv.step(np.float64(tau), np.float64(w), 1 / d.f_pwm)
        q.append(float(drv.i_q)); dd.append(float(drv.i_d))
    return np.array(q) / iq, np.array(dd)


header("PI design: Kp = L bw, Ki = R bw; phase margin = 90 deg - bw * delay")
fs = 20e3
for bw in [500, 1000, 3000]:
    y, _ = step_response(bw)
    pm = 90 - np.degrees(2 * np.pi * bw * 1.5 / fs)
    t90 = (np.argmax(y >= 0.9) + 1) / fs
    print(f"  bandwidth {bw:5d} Hz (bw Ts = {2*np.pi*bw/fs:.2f}): phase margin ~{pm:4.0f} deg, overshoot "
          f"{(y.max()-1)*100:5.1f} %, 90 % rise {t90*1e3:.2f} ms")
    if bw == 1000:
        os1 = y.max() - 1
    if bw == 3000:
        os3 = y.max() - 1
check("1 kHz at 20 kHz sampling: overshoot below 10 %", os1 < 0.10, f"{os1*100:.1f} %")
check("3 kHz: the 1.5-sample delay makes it ring (overshoot above 25 %)", os3 > 0.25, f"{os3*100:.1f} %")

header("cross-coupling at speed: an i_q step disturbs i_d")
import motorsim.foc as F

w = 300.0                                             # rad/s motor, we = 4200 rad/s
_, id_dec = step_response(1000, w=w, iq=20.0, periods=100)


# without feed-forward: run the PI loop by hand on the same plant
d = Drive(bw=2 * np.pi * 1000, N=1.0)
P = F.DqPlant(m)
i_d = i_q = z_d = z_q = 0.0; v_prev = (0.0, 0.0); Ts = 1 / d.f_pwm; we = m.p * w; out = []
iq_ref = 20.0
for _ in range(100):
    e_d, e_q = -i_d, iq_ref - i_q
    vd, vq = m.Ld * d.bw * e_d + z_d, m.Lq * d.bw * e_q + z_q
    z_d += m.Rs * d.bw * Ts * e_d; z_q += m.Rs * d.bw * Ts * e_q
    u = v_prev; v_prev = (vd, vq)
    for _s in range(10):
        dd_, dq_ = P.derivative(i_d, i_q, u[0], u[1], w)
        i_d += Ts / 10 * dd_; i_q += Ts / 10 * dq_
    out.append(i_d)
id_nodec = np.array(out)
print(f"  at {w:.0f} rad/s, i_q step to 20 A: peak |i_d| {np.abs(id_dec).max():.2f} A with decoupling, "
      f"{np.abs(id_nodec).max():.2f} A without")
ratio = np.abs(id_nodec).max() / np.abs(id_dec).max()
print(f"  decoupling helps {ratio:.1f}x, not completely: it uses currents one PWM period old, and the d-axis PI still"
      f" has to absorb we Lq di_q during the step")
check("decoupling feed-forward at least halves the i_d disturbance", ratio > 2.0, f"{ratio:.1f}x")
done()
