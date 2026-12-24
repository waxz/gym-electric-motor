"""High-level joint control laws that produce the torque reference for the drive."""
from . import xp


def pd_torque(q_ref, qd_ref, tau_ff, q, qd, kp, kd):
    """Joint impedance / 'position control' of a QDD robot: tau* = kp (q* - q) + kd (qd* - qd) + tau_ff.
    Torque (force) control is the same call with kp = kd = 0."""
    return kp * (q_ref - q) + kd * (qd_ref - qd) + tau_ff


def linear_dc_clip(tau, qd, stall, no_load_speed, effort_limit):
    """Isaac Lab's DCMotor clip (four-quadrant linear torque-speed line, capped at effort_limit), joint side."""
    top = xp.minimum(stall * (1.0 - qd / no_load_speed), effort_limit)
    bot = -xp.minimum(stall * (1.0 + qd / no_load_speed), effort_limit)
    return xp.clip(tau, bot, top)


def foc_envelope_clip(tau, qd, motor, drive):
    """Quasi-static FOC limit (i_d = 0, steady state): the i_q that keeps the dq voltage inside Vdc/sqrt(3) at this
    speed, from (we Lq i_q)^2 + (Rs i_q + we psi)^2 = Vmax^2, then the current limit. Joint side, any batch.
    Cheap like the linear DC clip, but it keeps the inductive voltage drop that the linear line ignores."""
    m, d = motor, drive
    we = m.p * d.N * qd
    a = (we * m.Lq) ** 2 + m.Rs ** 2
    bq = m.Rs * we * m.psi
    c = (we * m.psi) ** 2 - d.Vmax ** 2
    disc = xp.sqrt(xp.clip(bq * bq - a * c, 0.0, None))
    iq_hi = xp.clip((-bq + disc) / a, -d.Imax, d.Imax)
    iq_lo = xp.clip((-bq - disc) / a, -d.Imax, d.Imax)
    k = d.N * d.eta * m.Kt
    return xp.clip(tau, k * iq_lo, k * iq_hi)
