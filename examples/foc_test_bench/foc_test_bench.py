"""FOC test bench: test your own field-oriented current controller on one PMSM, with the simulation step equal to
the control step (one PWM period), the speed held as on a dynamometer, and the real one-period computation delay.

Workflow
  1. Motor and drive parameters (from a datasheet; see MOTOR / DRIVE below).
  2. The bench: Cont-CC-PMSM-v0 with tau = PWM period, ConstantSpeedLoad (dynamometer), DeadTimeProcessor(steps=1)
     (the action computed from sample k acts in period k+1, like firmware), no episode-ending constraints.
  3. Your controller: FOCController.control(i_sd, i_sq, epsilon, omega, i_sq_ref) -> three duty cycles in [-1, 1].
     Replace it with yours (or wrap compiled firmware code); the bench only needs that interface.
  4. Tests: current step at standstill and at speed (rise time, overshoot, cross-coupling), steady torque over a speed
     sweep up to the voltage limit, and a check that the bench runs at the requested operating point.

Notes on what this bench can and cannot show
  - GEM holds the dq voltage constant during a step (computed with the angle at the start of the step). A real inverter
    holds the phase voltages, which turn by omega_el * tau in the rotor frame during the period; firmware compensates
    with an angle advance of about 1.5 periods. Here 1.0 period is exact (the dead time); test the extra 0.5 period on a
    plant that holds abc voltages.
  - The converter is averaged: no PWM ripple, no ADC sampling instant. Use a finite converter with a smaller tau for those.

Run: python examples/foc_test_bench/foc_test_bench.py [--plot]
"""

import argparse
import math
import sys

import numpy as np

import gym_electric_motor as gem
from gym_electric_motor.physical_system_wrappers import DeadTimeProcessor
from gym_electric_motor.physical_systems.mechanical_loads import ConstantSpeedLoad

# 1. Parameters: an illustrative 48 V, 14-pole-pair robot-joint motor (not a specific product).
MOTOR = dict(p=14, r_s=0.17, l_d=6e-5, l_q=6e-5, psi_p=0.1 / 21, j_rotor=1e-4)
DRIVE = dict(u_dc=48.0, i_max=40.0, f_pwm=20e3, bandwidth_hz=1000.0)
TAU = 1.0 / DRIVE["f_pwm"]
KT = 1.5 * MOTOR["p"] * MOTOR["psi_p"]  # N m per A of i_sq (amplitude-invariant dq)


class FOCController:
    """PI current control in dq (Kp = L * bw, Ki = R * bw), speed-voltage decoupling, voltage limit u_dc/sqrt(3) with
    d-axis priority and conditional-integration anti-windup, inverse Park with an angle advance, SVPWM (min-max)."""

    def __init__(self, motor, drive, tau, angle_advance=1.0):
        self.m, self.tau, self.adv = motor, tau, angle_advance
        self.u_max = drive["u_dc"] / math.sqrt(3)
        self.u_dc = drive["u_dc"]
        self.bw = 2 * math.pi * drive["bandwidth_hz"]
        self.z = np.zeros(2)

    def control(self, i_sd, i_sq, epsilon, omega, i_sq_ref, i_sd_ref=0.0):
        m = self.m
        w_el = m["p"] * omega
        e = np.array([i_sd_ref - i_sd, i_sq_ref - i_sq])
        u = np.array([m["l_d"], m["l_q"]]) * self.bw * e + self.z
        u += [-w_el * m["l_q"] * i_sq, w_el * (m["l_d"] * i_sd + m["psi_p"])]  # decoupling
        u_d = float(np.clip(u[0], -self.u_max, self.u_max))
        u_q_lim = math.sqrt(max(self.u_max**2 - u_d**2, 0.0))
        u_q = float(np.clip(u[1], -u_q_lim, u_q_lim))
        if math.hypot(u[0], u[1]) <= self.u_max:  # anti-windup
            self.z += m["r_s"] * self.bw * self.tau * e
        th = epsilon + self.adv * w_el * self.tau
        u_a = u_d * math.cos(th) - u_q * math.sin(th)
        u_b = u_d * math.sin(th) + u_q * math.cos(th)
        abc = np.array([u_a, -u_a / 2 + math.sqrt(3) / 2 * u_b, -u_a / 2 - math.sqrt(3) / 2 * u_b])
        abc -= 0.5 * (abc.max() + abc.min())  # SVPWM
        return np.clip(abc / (self.u_dc / 2), -1.0, 1.0)  # leg voltage = duty * u_dc / 2


def make_bench(omega):
    """2. The bench at a held speed omega (rad/s)."""
    return gem.make(
        "Cont-CC-PMSM-v0",
        tau=TAU,
        constraints=(),
        load=ConstantSpeedLoad(omega_fixed=omega),
        motor=dict(
            motor_parameter=MOTOR,
            limit_values=dict(i=1.5 * DRIVE["i_max"], omega=800.0, u=DRIVE["u_dc"]),
            nominal_values=dict(i=DRIVE["i_max"], omega=600.0, u=DRIVE["u_dc"]),
        ),
        supply=dict(u_nominal=DRIVE["u_dc"]),
        physical_system_wrappers=(DeadTimeProcessor(steps=1),),
    )


def run(omega, i_sq_ref, settle=200, steps=60):
    """Hold i_sq = 0 for `settle` periods (the motor spins), then step to i_sq_ref. Returns (t, i_sd, i_sq, omega0)."""
    env = make_bench(omega)
    ps = env.unwrapped.physical_system
    names, lim = ps.state_names, ps.limits
    idx = {k: names.index(k) for k in ("omega", "i_sd", "i_sq", "epsilon")}
    ctrl = FOCController(MOTOR, DRIVE, TAU)
    (s, _), _ = env.reset()
    x = s * lim
    omega0 = x[idx["omega"]]
    log = []
    for k in range(settle + steps):
        ref = i_sq_ref if k >= settle else 0.0
        duty = ctrl.control(x[idx["i_sd"]], x[idx["i_sq"]], x[idx["epsilon"]], x[idx["omega"]], ref)
        (s, _), _, terminated, truncated, _ = env.step(duty)
        x = s * lim
        if k >= settle:
            log.append((x[idx["i_sd"]], x[idx["i_sq"]]))
    env.close()
    log = np.array(log)
    return np.arange(1, steps + 1) * TAU, log[:, 0], log[:, 1], omega0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()
    fails = []

    def check(name, ok, detail=""):
        print(f"  [{'ok' if ok else 'FAIL'}] {name}" + (f" ({detail})" if detail else ""))
        if not ok:
            fails.append(name)

    print(
        f"FOC test bench: step = PWM period = {TAU * 1e6:.0f} us, current-loop bandwidth "
        f"{DRIVE['bandwidth_hz']:.0f} Hz, Kt = {KT:.3f} N m/A"
    )

    print("\n4a. the bench runs where it is told to (dynamometer speed after reset)")
    for w in (300.0, 0.0):
        *_, w0 = run(w, 0.0, settle=0, steps=1)
        check(f"speed held at {w:.0f} rad/s", abs(w0 - w) < 1e-9, f"{w0:.1f} rad/s")

    print("\n4b. current step to 20 A")
    results = {}
    for w in (0.0, 300.0):
        t, i_d, i_q, _ = run(w, 20.0)
        y = i_q / 20.0
        rise = t[np.argmax(y >= 0.9)]
        results[w] = (t, i_d, i_q)
        print(
            f"  {w:5.0f} rad/s: 90 % rise {rise * 1e3:.2f} ms, overshoot {(y.max() - 1) * 100:4.1f} %, "
            f"peak |i_sd| {np.abs(i_d).max():.2f} A, final i_sq {i_q[-1]:.2f} A"
        )
        check(f"{w:.0f} rad/s: settles to the reference", abs(i_q[-1] - 20.0) < 0.1)
        check(f"{w:.0f} rad/s: overshoot below 10 %", y.max() < 1.10)
        check(f"{w:.0f} rad/s: rise within 3/bandwidth", rise < 3 / (2 * math.pi * DRIVE["bandwidth_hz"]))

    print("\n4c. steady torque for i_sq* = 40 A over speed (voltage limit u_dc/sqrt(3))")
    u_max = DRIVE["u_dc"] / math.sqrt(3)
    for w in (0.0, 200.0, 300.0, 360.0, 400.0):
        *_, i_q, _ = run(w, 40.0, settle=100, steps=400)
        w_el = MOTOR["p"] * w
        a = (w_el * MOTOR["l_q"]) ** 2 + MOTOR["r_s"] ** 2  # steady-state voltage-limited i_sq (i_sd = 0)
        b = MOTOR["r_s"] * w_el * MOTOR["psi_p"]
        c = (w_el * MOTOR["psi_p"]) ** 2 - u_max**2
        iq_lim = min(40.0, (-b + math.sqrt(max(b * b - a * c, 0.0))) / a)
        print(f"  {w:5.0f} rad/s: torque {KT * i_q[-1]:5.2f} N m (voltage-limited theory {KT * iq_lim:5.2f})")
        check(
            f"{w:.0f} rad/s: torque matches the voltage-limit theory within 0.05 N m",
            abs(KT * (i_q[-1] - iq_lim)) < 0.05,
        )

    if args.plot:
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(1, 2, figsize=(10, 3.5), sharey=True)
        for a_, (w, (t, i_d, i_q)) in zip(ax, results.items()):
            a_.plot(t * 1e3, i_q, label="i_sq")
            a_.plot(t * 1e3, i_d, label="i_sd")
            a_.set_title(f"{w:.0f} rad/s")
            a_.set_xlabel("time after the step (ms)")
        ax[0].set_ylabel("current (A)")
        ax[0].legend()
        plt.tight_layout()
        plt.show()

    print("\nall checks passed" if not fails else f"\nFAILED: {fails}")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
