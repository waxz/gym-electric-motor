"""Batched FOC: the controller (the algorithm under test) and a drive that runs it on a dq PMSM behind a gear.
numpy or torch, any batch shape."""
from __future__ import annotations

import math

from . import xp
from .params import PMSM, Drive


class DqPlant:
    """dq PMSM electrical model (amplitude-invariant), the same equations as gym-electric-motor:
        Ld di_d/dt = u_d - Rs i_d + we Lq i_q
        Lq di_q/dt = u_q - Rs i_q - we (Ld i_d + psi),      we = p w_m
        tau_m = 1.5 p (psi + (Ld - Lq) i_d) i_q
    Any object with the same derivative() and torque() can replace it (gem_bridge.GemPlant does)."""

    def __init__(self, m: PMSM):
        self.m = m

    def derivative(self, i_d, i_q, u_d, u_q, w_m):
        m = self.m
        we = m.p * w_m
        return ((u_d - m.Rs * i_d + we * m.Lq * i_q) / m.Ld,
                (u_q - m.Rs * i_q - we * (m.Ld * i_d + m.psi)) / m.Lq)

    def torque(self, i_d, i_q):
        m = self.m
        return 1.5 * m.p * (m.psi + (m.Ld - m.Lq) * i_d) * i_q


def rotate(a, b, phi):
    """Rotate the vector (a, b) by phi: the dq coordinates of a voltage set in a frame phi ahead of the rotor."""
    if xp.is_torch(phi) or xp.is_torch(a):
        import torch
        c, s = torch.cos(torch.as_tensor(phi)), torch.sin(torch.as_tensor(phi))
    else:
        import numpy as np
        c, s = np.cos(phi), np.sin(phi)
    return a * c - b * s, a * s + b * c


class FOCController:
    """One FOC current-loop period, the algorithm a drive's firmware runs every PWM period:

        sampled i_d, i_q (and we) -> PI per axis (Kp = L bw, Ki = Rs bw) + speed-voltage decoupling feed-forward
        -> voltage limit Vdc/sqrt(3) ("d_priority" or "scale") with conditional-integration anti-windup -> v_d, v_q
        -> (abc_duties) inverse Park at theta + angle_comp * we * Ts, min-max injection (SVPWM), duties in [-1, 1].

    Kept separate from any plant, so the same code can run on motorsim, on gym-electric-motor, or be replaced by
    firmware code (for example through ctypes) and tested on both."""

    def __init__(self, motor: PMSM, drive: Drive, like):
        self.m, self.d = motor, drive
        z = xp.zeros_like(like)
        self.z_d, self.z_q = z, z
        self.free = z == z

    def reset(self, mask=None):
        def r(a):
            return a * 0 if mask is None else a * ~mask
        self.z_d, self.z_q = r(self.z_d), r(self.z_q)

    def compute(self, i_d, i_q, iq_ref, we, Ts, id_ref=0.0):
        m, d = self.m, self.d
        e_d, e_q = id_ref - i_d, iq_ref - i_q
        vd = m.Ld * d.bw * e_d + self.z_d
        vq = m.Lq * d.bw * e_q + self.z_q
        if d.decouple:
            vd = vd - we * m.Lq * i_q
            vq = vq + we * (m.Ld * i_d + m.psi)
        mag = xp.sqrt(vd * vd + vq * vq) + 1e-12
        free = mag <= d.Vmax
        if d.saturation == "scale":                       # shrink the vector, keep its direction
            scale = xp.minimum(d.Vmax / mag, 1.0)
            vd_s, vq_s = vd * scale, vq * scale
        else:                                             # d-axis priority: v_d first, v_q gets what is left
            vd_s = xp.clip(vd, -d.Vmax, d.Vmax)
            vq_lim = xp.sqrt(xp.clip(d.Vmax ** 2 - vd_s * vd_s, 0.0, None))
            vq_s = xp.clip(vq, -vq_lim, vq_lim)
        Ki = m.Rs * d.bw
        self.z_d = self.z_d + Ki * Ts * e_d * free
        self.z_q = self.z_q + Ki * Ts * e_q * free
        self.free = free
        return vd_s, vq_s

    def abc_duties(self, vd, vq, theta_e, we, Ts):
        """Inverse Park at the compensated angle, min-max zero-sequence injection, normalised to [-1, 1] per leg
        (leg voltage = duty * Vdc / 2, gym-electric-motor's B6 bridge convention)."""
        import numpy as np
        th = theta_e + self.d.angle_comp * we * Ts
        va = vd * np.cos(th) - vq * np.sin(th)
        vb_ = vd * np.sin(th) + vq * np.cos(th)
        abc = np.array([va, -va / 2 + math.sqrt(3) / 2 * vb_, -va / 2 - math.sqrt(3) / 2 * vb_])
        abc = abc - 0.5 * (abc.max(0) + abc.min(0))
        return np.clip(abc / (self.d.Vdc / 2), -1.0, 1.0)


class FOCDrive:
    """Torque-controlled joint drive: FOCController on a dq plant behind a gear.

    step(tau_ref, qd, dt) runs round(dt f_pwm) current-loop periods with the joint speed qd frozen and returns the
    mean joint torque over dt. With dt = 1/f_pwm the simulation step equals the control step (single-motor FOC tests).

    How the applied voltage is held over a period (Drive.hold):
      "dq":  constant in the rotor frame (ideal; what gym-electric-motor does);
      "abc": constant phase voltages, as a real PWM inverter does, so in dq it turns back by we*s during the period.
    The controller computed it delay_periods earlier and advanced its angle by angle_comp periods (Drive.angle_comp),
    so over the period it sits at (angle_comp - delay) * we * Ts - we * s (abc) or (angle_comp - delay) * we * Ts (dq)
    from the rotor frame.

    Sensor delays (Drive.encoder_delay, Drive.current_delay, seconds): the controller's Park angle is
    theta(t - encoder_delay) and its current sample is i(t - current_delay). At the frozen speed of a step this rotates
    the measured dq currents by we * (encoder_delay - current_delay) and the applied voltage by -we * encoder_delay.
    The current history is kept in whole PWM periods (current_delay rounded); the rotations use the exact values."""

    def __init__(self, motor: PMSM, drive: Drive, like, plant=None, controller=None):
        """like: an array (numpy or torch) with the batch shape, dtype and device to use, e.g. np.zeros(12)."""
        self.m, self.d = motor, drive
        self.plant = plant or DqPlant(motor)
        self.ctrl = controller or FOCController(motor, drive, like)
        z = xp.zeros_like(like)
        self.i_d, self.i_q = z, z
        self._v = [(z, z)] * max(1, drive.delay_periods)      # queue of voltages waiting to be applied
        self._ih = [(z, z)] * (int(round(drive.current_delay * drive.f_pwm)) + 1)   # current samples, oldest first
        self.v_mag = z
        self.saturated = z

    def reset(self, mask=None):
        """mask: boolean array of batch elements to reset (None: all)."""
        def r(a):
            return a * 0 if mask is None else a * ~mask
        self.i_d, self.i_q = r(self.i_d), r(self.i_q)
        self.ctrl.reset(mask)
        self._v = [(r(a), r(b)) for a, b in self._v]
        self._ih = [(r(a), r(b)) for a, b in self._ih]

    def iq_ref(self, tau_ref):
        d = self.d
        return xp.clip(tau_ref / (d.N * d.eta * self.m.Kt), -d.Imax, d.Imax)

    def step(self, tau_ref, qd, dt: float):
        m, d, P = self.m, self.d, self.plant
        n = max(1, int(round(dt * d.f_pwm)))
        Ts = dt / n
        w_m = d.N * qd
        we = m.p * w_m
        iq_ref = self.iq_ref(tau_ref)
        tau_sum = xp.zeros_like(qd)
        sat_sum = xp.zeros_like(qd)
        phi0 = (d.angle_comp - max(1, d.delay_periods)) * we * Ts - we * d.encoder_delay
        sensed = d.encoder_delay != 0 or d.current_delay != 0
        for _ in range(n):
            if sensed:                                   # what the controller measures
                self._ih.append((self.i_d, self.i_q))
                hd, hq = self._ih.pop(0)
                md, mq = rotate(hd, hq, we * (d.encoder_delay - d.current_delay))
            else:
                md, mq = self.i_d, self.i_q
            vd_s, vq_s = self.ctrl.compute(md, mq, iq_ref, we, Ts)
            free = self.ctrl.free
            self._v.append((vd_s, vq_s))
            u_d, u_q = self._v.pop(0)
            self.v_mag = xp.sqrt(vd_s * vd_s + vq_s * vq_s)
            if d.hold == "abc":
                u = [rotate(u_d, u_q, phi0 - we * s) for s in (0.0, 0.5 * Ts, Ts)]
            elif d.angle_comp != max(1, d.delay_periods) or d.encoder_delay != 0:
                u = [rotate(u_d, u_q, phi0)] * 3
            else:
                u = [(u_d, u_q)] * 3
            # RK4 over one period, rotor speed frozen
            i_d, i_q = self.i_d, self.i_q
            k1 = P.derivative(i_d, i_q, *u[0], w_m)
            k2 = P.derivative(i_d + 0.5 * Ts * k1[0], i_q + 0.5 * Ts * k1[1], *u[1], w_m)
            k3 = P.derivative(i_d + 0.5 * Ts * k2[0], i_q + 0.5 * Ts * k2[1], *u[1], w_m)
            k4 = P.derivative(i_d + Ts * k3[0], i_q + Ts * k3[1], *u[2], w_m)
            self.i_d = i_d + Ts / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
            self.i_q = i_q + Ts / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
            tau_sum = tau_sum + P.torque(self.i_d, self.i_q)
            sat_sum = sat_sum + (~free if not xp.is_torch(free) else (~free).to(qd.dtype))
        self.saturated = sat_sum / n
        return d.N * d.eta * tau_sum / n

    def reflected_inertia(self) -> float:
        """Joint armature to put in the physics engine: N^2 Jr."""
        return self.d.N ** 2 * self.m.Jr
