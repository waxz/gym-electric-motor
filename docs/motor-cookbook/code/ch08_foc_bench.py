"""Chapter 8: a single-motor FOC test bench. Simulation step = control step = one PWM period (50 us).
The motor alone (no gear, no robot) with its speed held, as on a dynamometer. One FOCController, several plants:
  - gym-electric-motor (GEM): averaged B6 inverter, voltage held in dq over a step, optional one-step dead time;
  - motorsim, voltage held in dq (the same ideal assumption) or in abc (as a real PWM inverter holds it).
Run with an interpreter that has gym-electric-motor for the GEM part (GEM_PYTHON); without it that part is skipped."""
import time
import warnings
from dataclasses import replace

import numpy as np

from common import check, done, header
from motorsim import FOCController, FOCDrive, example_qdd

warnings.filterwarnings("ignore")
m, d0 = example_qdd()
d0 = replace(d0, N=1.0)                                 # the motor alone
Ts = 1 / d0.f_pwm
n_steps = 60                                            # 3 ms
iq_step = 20.0


SETTLE = 200                                            # 10 ms at i_q = 0 before every step (the motor spins)


def run_motorsim(w, hold="dq", comp=1.0, iq=iq_step, n=n_steps, iq0=0.0, settle=SETTLE, bw=None):
    d = replace(d0, hold=hold, angle_comp=comp, bw=bw or d0.bw)
    drv = FOCDrive(m, d, np.float64(0.0))
    for _ in range(settle):
        drv.step(np.float64(iq0 * m.Kt), np.float64(w), Ts)
    out = []
    for _ in range(n):
        drv.step(np.float64(iq * m.Kt), np.float64(w), Ts)
        out.append((float(drv.i_d), float(drv.i_q)))
    return np.array(out)


try:
    import gym_electric_motor as gem
    from gym_electric_motor.physical_systems.mechanical_loads import ConstantSpeedLoad
    from gym_electric_motor.physical_system_wrappers import DeadTimeProcessor
    HAVE_GEM = True
except ImportError:
    HAVE_GEM = False


def make_gem(w, dead_time=True):
    wr = (DeadTimeProcessor(steps=1),) if dead_time else ()
    # GEM 3.0.3 bug: MechanicalLoad shallow-copies its default initializer, so ConstantSpeedLoad instances share the
    # nested "states" dict and an omega_fixed=0 load runs at the previous load's speed. A fresh initializer avoids it.
    load = ConstantSpeedLoad(omega_fixed=w, load_initializer={"states": {"omega": w}})
    env = gem.make("Cont-CC-PMSM-v0", tau=Ts, constraints=(), load=load,
                   motor=dict(motor_parameter=dict(p=m.p, r_s=m.Rs, l_d=m.Ld, l_q=m.Lq, psi_p=m.psi, j_rotor=m.Jr),
                              limit_values=dict(i=60.0, omega=600.0, u=d0.Vdc),
                              nominal_values=dict(i=40.0, omega=500.0, u=d0.Vdc)),
                   supply=dict(u_nominal=d0.Vdc), physical_system_wrappers=wr)
    return env


def run_gem(w, dead_time=True, n=n_steps, iq=iq_step, bw=None, settle=0):
    env = make_gem(w, dead_time)
    ps = env.unwrapped.physical_system
    names, lim = ps.state_names, ps.limits
    ix = {k: names.index(k) for k in ("i_sd", "i_sq", "epsilon")}
    d = replace(d0, angle_comp=1.0 if dead_time else 0.0, bw=bw or d0.bw)
    ctrl = FOCController(m, d, np.float64(0.0))
    (s, _), _ = env.reset()
    x = s * lim
    we = m.p * w
    out = []
    t0 = time.perf_counter()
    for k in range(settle + n):
        vd, vq = ctrl.compute(x[ix["i_sd"]], x[ix["i_sq"]], iq if k >= settle else 0.0, we, Ts)
        duty = ctrl.abc_duties(vd, vq, x[ix["epsilon"]], we, Ts)
        (s, _), _, term, trunc, _ = env.step(duty)
        x = s * lim
        if k >= settle:
            out.append((x[ix["i_sd"]], x[ix["i_sq"]]))
    return np.array(out), (time.perf_counter() - t0) / (settle + n)


def metrics(tr, iq=iq_step):
    y = tr[:, 1] / iq
    k90 = int(np.argmax(y >= 0.9)) + 1
    return dict(t90=k90 * Ts * 1e3, over=(y.max() - 1) * 100, id_peak=float(np.abs(tr[:, 0]).max()),
                iq_end=float(tr[-1, 1]), id_end=float(tr[-1, 0]))


def show(name, tr):
    r = metrics(tr)
    print(f"  {name:44} 90 % rise {r['t90']:.2f} ms, overshoot {r['over']:5.1f} %, peak |i_d| {r['id_peak']:5.2f} A,"
          f" end i_q {r['iq_end']:6.2f} A")
    return r


def main():
    header("1. the same FOC code on GEM and on motorsim (both hold the voltage in dq)")
    if HAVE_GEM:
        import importlib.metadata as md
        print(f"  gym-electric-motor {md.version('gym-electric-motor')}, step {Ts*1e6:.0f} us, i_q step 0 -> {iq_step:.0f} A")
        worst = 0.0
        for w in [0.0, 300.0]:
            g, cost = run_gem(w, settle=SETTLE)
            s_ = run_motorsim(w)
            diff = np.abs(g - s_).max()
            worst = max(worst, diff)
            print(f"  speed {w:5.0f} rad/s (we Ts = {m.p*w*Ts:.2f} rad): max |GEM - motorsim| = {diff:.2e} A")
        check("GEM and motorsim give the same currents for the same controller", worst < 0.05, f"{worst:.2e} A")
        print("  GEM's default env has no computation delay: an action acts in the step it was computed from. A real")
        print("  drive applies it one period later. The same PI tuning, i_q step at standstill:")
        res = {}
        for bw_hz in (1000.0, 3000.0):
            for dt in (False, True):
                r = metrics(run_gem(0.0, dead_time=dt, bw=2 * np.pi * bw_hz)[0])
                res[(bw_hz, dt)] = r
                print(f"    bandwidth {bw_hz:5.0f} Hz, {'one-step DeadTimeProcessor' if dt else 'GEM default (no delay)':27}:"
                      f" overshoot {r['over']:5.1f} %, 90 % rise {r['t90']:.2f} ms")
        check("a 3 kHz tuning looks fine without the delay (overshoot < 10 %) and rings with it (> 50 %)",
              res[(3000.0, False)]["over"] < 10 and res[(3000.0, True)]["over"] > 50)
        s_cost = time.perf_counter(); run_motorsim(300.0, n=2000); s_cost = (time.perf_counter() - s_cost) / 2000
        print(f"  cost per 50 us step: GEM {cost*1e6:.0f} us, motorsim (scalar numpy) {s_cost*1e6:.0f} us"
              f" -> 1 s of motor time: GEM {cost/Ts:.0f} s, motorsim {s_cost/Ts:.1f} s")
    else:
        print("  skipped: gym-electric-motor is not installed (set GEM_PYTHON)")

    header("2. what holding the voltage in abc (a real inverter) changes, at 300 rad/s (we Ts = 0.21 rad)")
    w = 300.0
    R = {}
    for name, hold, comp in [("dq hold (ideal, = GEM)", "dq", 1.0), ("abc hold, angle advance 1.0 period", "abc", 1.0),
                             ("abc hold, angle advance 1.5 periods", "abc", 1.5), ("abc hold, no angle advance", "abc", 0.0)]:
        R[name] = show(name, run_motorsim(w, hold, comp))
    a1, a15, a0 = (R["abc hold, angle advance 1.0 period"], R["abc hold, angle advance 1.5 periods"],
                   R["abc hold, no angle advance"])
    ideal = R["dq hold (ideal, = GEM)"]
    check("abc hold with a 1.5-period advance behaves like the ideal dq plant (peak |i_d| within 0.5 A)",
          abs(a15["id_peak"] - ideal["id_peak"]) < 0.5)
    check("without enough angle advance, an i_q step disturbs i_d more", a0["id_peak"] > a1["id_peak"] > a15["id_peak"])

    header("3. torque near the voltage limit (i_q* = 40 A, held speed, after 20 ms)")
    print(f"  {'speed':>9} {'we Ts':>6} {'dq hold':>8} {'abc, 1.0':>9} {'abc, 1.5':>9} {'abc, 0':>8}   (torque, N m)")
    lost = {}
    for w in [300.0, 360.0, 390.0]:
        row = []
        for hold, comp in [("dq", 1.0), ("abc", 1.0), ("abc", 1.5), ("abc", 0.0)]:
            tr = run_motorsim(w, hold, comp, iq=40.0, n=400)
            row.append(1.5 * m.p * m.psi * tr[-1, 1])
        lost[w] = row
        print(f"  {w:5.0f} rad/s {m.p*w*Ts:6.2f} {row[0]:8.2f} {row[1]:9.2f} {row[2]:9.2f} {row[3]:8.2f}")
    check("near the voltage limit, the angle advance decides the torque (0 vs 1.5 periods differ by > 5 %)",
          lost[360.0][2] > 1.05 * lost[360.0][3])
    check("with a 1.5-period advance the real inverter reaches the ideal-plant torque (within 2 % of 4 N m)",
          all(abs(r[2] - r[0]) < 0.02 * m.Kt * 40.0 for r in lost.values()))
    done()


if __name__ == "__main__":
    main()
