"""Chapter 18: motorsim on the GPU and as an Isaac Lab actuator (headless: the actuator API, not a full scene).
Run with Isaac Lab's interpreter: ISAAC_PYTHON=/path/to/python python run_all.py"""
import time

import numpy as np

from common import check, done, header

try:
    import torch
except ImportError:
    print("skipped: torch is not installed (set ISAAC_PYTHON)"); raise SystemExit(0)
from motorsim import FOCDrive, example_qdd, foc_envelope_clip

dev = "cuda:0" if torch.cuda.is_available() else "cpu"
print(f"  torch {torch.__version__}, device {dev}")
m, d = example_qdd()

header("torch backend = numpy backend (float64, random batch)")
rng = np.random.default_rng(0)
B = (64, 12)
tau = rng.uniform(-40, 40, B); qd = rng.uniform(-45, 45, B)
dn = FOCDrive(m, d, np.zeros(B)); dt_ = FOCDrive(m, d, torch.zeros(B, dtype=torch.float64, device=dev))
worst = 0.0
for k in range(20):
    a = dn.step(tau, qd, 0.0025)
    b = dt_.step(torch.tensor(tau, device=dev), torch.tensor(qd, device=dev), 0.0025).cpu().numpy()
    worst = max(worst, np.abs(a - b).max())
check("same joint torque over 20 steps of 2.5 ms", worst < 1e-9, f"{worst:.1e} N m")
env_np = foc_envelope_clip(tau, qd, m, d)
env_t = foc_envelope_clip(torch.tensor(tau, device=dev), torch.tensor(qd, device=dev), m, d).cpu().numpy()
check("same envelope clip", np.abs(env_np - env_t).max() < 1e-9)

header("speed: 4096 robots x 12 joints, float32")
B = (4096, 12)
T = torch.zeros(B, device=dev) + 10.0; W = torch.zeros(B, device=dev) + 20.0
cost = {}
for key, name, fn in [("foc5", "FOC drive, 20 kHz loop in a 5 ms step (100 periods)",
                  lambda drv: drv.step(T, W, 0.005)),
                 ("foc25", "FOC drive, 20 kHz loop in a 2.5 ms step (50 periods)",
                  lambda drv: drv.step(T, W, 0.0025)),
                 ("env", "quasi-static envelope (no state)", lambda drv: foc_envelope_clip(T, W, m, d))]:
    drv = FOCDrive(m, d, torch.zeros(B, device=dev))
    fn(drv)
    if dev.startswith("cuda"):
        torch.cuda.synchronize()
    t0 = time.perf_counter()
    for _ in range(20):
        fn(drv)
    if dev.startswith("cuda"):
        torch.cuda.synchronize()
    ms = (time.perf_counter() - t0) / 20 * 1e3
    print(f"  {name:55} {ms:8.2f} ms per physics step")
    cost[key] = ms
check("the envelope is at least 20x cheaper than the full drive", cost["foc25"] > 20 * cost["env"],
      f"{cost['foc25']:.1f} vs {cost['env']:.2f} ms")
print("  (eager PyTorch: each of the ~50 operations per PWM period is one kernel launch. A CUDA graph of the 5 ms\n"
      "   step measured 15.6 ms here, but needs the drive state updated in place first; not done yet)")

header("Isaac Lab actuator API (headless)")
try:
    from isaaclab.utils.types import ArticulationActions
    from motorsim.isaac_adapter import FOCActuatorCfg, FOCEnvelopeActuatorCfg
except Exception as e:  # isaaclab missing or not importable
    print(f"  skipped: {type(e).__name__}: {e}")
    done(); raise SystemExit(0)
names = [f"j{k}" for k in range(12)]
n_env = 8
cfg = FOCActuatorCfg(joint_names_expr=[".*"], stiffness=400.0, damping=3.0, sim_dt=0.0025,
                     armature=d.N**2 * m.Jr)
act = cfg.class_type(cfg, joint_names=names, joint_ids=slice(None), num_envs=n_env, device=dev)
ref = FOCDrive(m, d, np.zeros((n_env, 12)))
q = rng.uniform(-1, 1, (n_env, 12)); qd = rng.uniform(-40, 40, (n_env, 12)); qs = rng.uniform(-1, 1, (n_env, 12))
worst = 0.0
for k in range(10):
    a = ArticulationActions(joint_positions=torch.tensor(qs, device=dev, dtype=torch.float32),
                            joint_velocities=torch.zeros(n_env, 12, device=dev),
                            joint_efforts=torch.zeros(n_env, 12, device=dev))
    out = act.compute(a, torch.tensor(q, device=dev, dtype=torch.float32),
                      torch.tensor(qd, device=dev, dtype=torch.float32)).joint_efforts.cpu().numpy()
    exp = ref.step(400.0 * (qs - q) - 3.0 * qd, qd, 0.0025)
    worst = max(worst, np.abs(out - exp).max())
check("FOCActuator.compute (float32, GPU) = numpy drive", worst < 2e-3 * 36, f"{worst:.2e} N m")
act.reset([0, 3])
check("reset clears the drive state of the chosen robots only",
      float(act.drive.i_q[0].abs().max()) == 0.0 and float(act.drive.i_q[1].abs().max()) > 0.0)
cfg2 = FOCEnvelopeActuatorCfg(joint_names_expr=[".*"], stiffness=400.0, damping=3.0)
act2 = cfg2.class_type(cfg2, joint_names=names, joint_ids=slice(None), num_envs=n_env, device=dev)
a = ArticulationActions(joint_positions=torch.tensor(qs, device=dev, dtype=torch.float32),
                        joint_velocities=torch.zeros(n_env, 12, device=dev),
                        joint_efforts=torch.zeros(n_env, 12, device=dev))
out2 = act2.compute(a, torch.tensor(q, device=dev, dtype=torch.float32),
                    torch.tensor(qd, device=dev, dtype=torch.float32)).joint_efforts.cpu().numpy()
check("FOCEnvelopeActuator = envelope formula", np.abs(out2 - foc_envelope_clip(400.0 * (qs - q) - 3.0 * qd, qd, m, d)).max() < 1e-3)
print("  not tested here: a full Isaac Sim scene (Articulation with these actuators); see chapter 18")
done()
