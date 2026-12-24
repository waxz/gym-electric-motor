"""Write golden trajectories from gym-electric-motor for the C++ tests (cpp/tests/test_gem_golden.cpp).

    python cpp/tools/make_golden.py OUT_DIR

Each scenario writes OUT_DIR/<name>.params (key=value) and OUT_DIR/<name>.csv: row 0 is the state after reset, row k
the state after the k-th action. Columns: the action (3 duties or 1 switching state), then GEM's state in physical
units (omega, torque, i_a, i_b, i_c, i_sd, i_sq, u_a, u_b, u_c, u_sd, u_sq, epsilon, u_sup).
"""
import importlib.util
import math
import os
import sys
import warnings

import numpy as np

warnings.filterwarnings("ignore")
import gym_electric_motor as gem  # noqa: E402
from gym_electric_motor.physical_system_wrappers import DeadTimeProcessor  # noqa: E402
from gym_electric_motor.physical_systems.mechanical_loads import (  # noqa: E402
    ConstantSpeedLoad,
    ExternalSpeedLoad,
    PolynomialStaticLoad,
)

STATE = ["omega", "torque", "i_a", "i_b", "i_c", "i_sd", "i_sq", "u_a", "u_b", "u_c", "u_sd", "u_sq", "epsilon", "u_sup"]
QDD = dict(p=14, r_s=0.17, l_d=6e-5, l_q=6e-5, psi_p=0.1 / 21, j_rotor=1e-4)
HERE = os.path.dirname(os.path.abspath(__file__))


def make(env_id, motor, u_sup, tau, load, interlocking=0.0, dead_time=0):
    kw = dict(tau=tau, constraints=(), load=load, supply=dict(u_nominal=u_sup),
              physical_system_wrappers=(DeadTimeProcessor(steps=dead_time),) if dead_time else ())
    if motor is not None:
        kw["motor"] = dict(motor_parameter=motor, limit_values=dict(i=400.0, omega=2000.0, u=u_sup),
                           nominal_values=dict(i=300.0, omega=1500.0, u=u_sup))
    if interlocking:
        kw["converter"] = dict(interlocking_time=interlocking)
    return gem.make(env_id, **kw)


def record(env, actions):
    ps = env.unwrapped.physical_system
    idx = [ps.state_names.index(k) for k in STATE]
    (s, _), _ = env.reset(seed=0)
    rows = [np.r_[np.zeros(np.size(actions[0])), (s * ps.limits)[idx]]]
    for a in actions:
        (s, _), *_ = env.step(a)
        rows.append(np.r_[np.atleast_1d(a).astype(float), (s * ps.limits)[idx]])
    return np.array(rows)


def motor_params(env):
    mp = env.unwrapped.physical_system.electrical_motor.motor_parameter
    return dict(p=mp["p"], r_s=mp["r_s"], l_d=mp["l_d"], l_q=mp["l_q"], psi_p=mp.get("psi_p", 0.0),
                j_rotor=mp["j_rotor"])


def write(out, name, params, data):
    with open(os.path.join(out, name + ".params"), "w") as f:
        for k, v in params.items():
            f.write(f"{k}={v!r}\n" if isinstance(v, float) else f"{k}={v}\n")
    np.savetxt(os.path.join(out, name + ".csv"), data, delimiter=",", fmt="%.17g")
    print(f"  {name}: {len(data) - 1} steps")


def main(out):
    os.makedirs(out, exist_ok=True)
    rng = np.random.default_rng(0)
    cont = lambda n, s=1.0: [rng.uniform(-s, s, 3) for _ in range(n)]  # noqa: E731

    def scenario(name, env_id, motor, u_sup, tau, load_kind, load_args, actions, interlocking=0.0, dead_time=0,
                 converter="cont", extra=None):
        if load_kind == "constant":
            load = ConstantSpeedLoad(omega_fixed=load_args["omega"], load_initializer={"states": {"omega": load_args["omega"]}})
        elif load_kind == "polynomial":
            load = PolynomialStaticLoad(load_parameter=dict(a=load_args["a"], b=load_args["b"], c=load_args["c"],
                                                            j_load=load_args["j_load"]))
        else:
            o, a_, f = load_args["offset"], load_args["amplitude"], load_args["frequency"]
            load = ExternalSpeedLoad(speed_profile=lambda t: o + a_ * math.sin(2 * math.pi * f * t), tau=tau)
        env = make(env_id, motor, u_sup, tau, load, interlocking, dead_time)
        data = record(env, actions)
        params = dict(converter=converter, tau=tau, u_sup=u_sup, interlocking_time=interlocking,
                      dead_time_steps=dead_time, load=load_kind, **{f"load_{k}": float(v) for k, v in load_args.items()},
                      **{f"motor_{k}": float(v) for k, v in motor_params(env).items()}, **(extra or {}))
        write(out, name, params, data)

    scenario("pmsm_cont_constant", "Cont-CC-PMSM-v0", None, 300.0, 1e-4, "constant", dict(omega=100.0), cont(300, 0.3))
    scenario("pmsm_cont_interlocking", "Cont-CC-PMSM-v0", None, 300.0, 1e-4, "constant", dict(omega=100.0),
             cont(300, 0.3), interlocking=2e-6)
    scenario("pmsm_cont_dead_time", "Cont-CC-PMSM-v0", None, 300.0, 1e-4, "constant", dict(omega=100.0),
             cont(300, 0.3), dead_time=1)
    scenario("qdd_cont_polynomial", "Cont-CC-PMSM-v0", QDD, 48.0, 5e-5, "polynomial",
             dict(a=0.01, b=1e-3, c=1e-5, j_load=1e-4), cont(2000, 0.15))
    scenario("pmsm_cont_external", "Cont-CC-PMSM-v0", None, 300.0, 1e-4, "external",
             dict(offset=100.0, amplitude=50.0, frequency=20.0), cont(400, 0.3))
    scenario("synrm_cont_constant", "Cont-CC-SynRM-v0", None, 300.0, 1e-4, "constant", dict(omega=80.0), cont(300, 0.3))
    scenario("pmsm_finite_interlocking", "Finite-CC-PMSM-v0", None, 300.0, 1e-5, "constant", dict(omega=150.0),
             [int(a) for a in rng.integers(0, 8, 500)], interlocking=2e-6, converter="finite")

    # Closed loop: the Python reference FOC of examples/foc_test_bench on GEM; the C++ test runs gem::FocPi instead.
    spec = importlib.util.spec_from_file_location(
        "foc_test_bench", os.path.join(HERE, "..", "..", "examples", "foc_test_bench", "foc_test_bench.py"))
    fb = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fb)
    w, iq_ref, settle, steps = 300.0, 20.0, 200, 300
    env = fb.make_bench(w)
    ps = env.unwrapped.physical_system
    idx = [ps.state_names.index(k) for k in STATE]
    ix = {k: ps.state_names.index(k) for k in ("i_sd", "i_sq", "epsilon", "omega")}
    ctrl = fb.FOCController(fb.MOTOR, fb.DRIVE, fb.TAU)
    (s, _), _ = env.reset()
    x = s * ps.limits
    rows = [np.r_[np.zeros(3), x[idx]]]
    for k in range(settle + steps):
        ref = iq_ref if k >= settle else 0.0
        duty = ctrl.control(x[ix["i_sd"]], x[ix["i_sq"]], x[ix["epsilon"]], x[ix["omega"]], ref)
        (s, _), *_ = env.step(duty)
        x = s * ps.limits
        rows.append(np.r_[duty, x[idx]])
    write(out, "foc_closed_loop", dict(converter="cont", tau=fb.TAU, u_sup=fb.DRIVE["u_dc"], interlocking_time=0.0,
                                       dead_time_steps=1, load="constant", load_omega=w,
                                       **{f"motor_{k}": float(v) for k, v in fb.MOTOR.items()},
                                       foc_bandwidth_hz=fb.DRIVE["bandwidth_hz"], foc_i_q_ref=iq_ref,
                                       foc_settle=settle), np.array(rows))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "golden")
