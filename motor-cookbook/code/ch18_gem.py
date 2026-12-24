"""Chapter 18: gym-electric-motor without its Gymnasium environment.
(1) GEM's PMSM equations = motorsim's DqPlant at random states. (2) The FOC drive with GEM's motor object as the
plant, on a MuJoCo joint, against motorsim's own plant. Run with an interpreter that has gym-electric-motor
(and mujoco for part 2): GEM_PYTHON=/path/to/python python run_all.py"""
import warnings

import numpy as np

from common import check, done, header

warnings.filterwarnings("ignore")
try:
    from gym_electric_motor.physical_systems.electric_motors import PermanentMagnetSynchronousMotor
except ImportError:
    print("skipped: gym-electric-motor is not installed (set GEM_PYTHON)"); raise SystemExit(0)
import importlib.metadata as md

from motorsim import Drive, DqPlant, FOCDrive, example_qdd
from motorsim.gem_bridge import GemPlant, pmsm_from_gem

print(f"  gym-electric-motor {md.version('gym-electric-motor')}")
header("GEM's default PMSM vs motorsim's equations")
g = PermanentMagnetSynchronousMotor()
mine = pmsm_from_gem(g)
P, G = DqPlant(mine), GemPlant(g)
rng = np.random.default_rng(1)
worst_d, worst_t = 0.0, 0.0
for _ in range(1000):
    i_d, i_q, u_d, u_q = rng.uniform(-300, 300, 4)
    w = rng.uniform(-400, 400)
    a, b = P.derivative(i_d, i_q, u_d, u_q, w), G.derivative(i_d, i_q, u_d, u_q, w)
    worst_d = max(worst_d, abs(a[0] - b[0]) / (abs(b[0]) + 1), abs(a[1] - b[1]) / (abs(b[1]) + 1))
    worst_t = max(worst_t, abs(P.torque(i_d, i_q) - G.torque(i_d, i_q)))
print(f"  {mine}")
check("same current derivatives at 1000 random states (interior PM: Ld != Lq)", worst_d < 1e-10, f"relative {worst_d:.1e}: float rounding")
check("same torque", worst_t < 1e-9, f"{worst_t:.1e}")

header("GEM's motor object driving a joint through motorsim's FOC loop")
m, d = example_qdd()
from gym_electric_motor.physical_systems.electric_motors import PermanentMagnetSynchronousMotor as PM
g2 = PM(motor_parameter=dict(p=m.p, r_s=m.Rs, l_d=m.Ld, l_q=m.Lq, psi_p=m.psi, j_rotor=m.Jr))
J, dt = 0.01 + d.N**2 * m.Jr, 1e-3
out = {}
for name, plant in [("motorsim", None), ("GEM", GemPlant(g2))]:
    drv = FOCDrive(m, d, np.float64(0.0), plant=plant)
    q = qd = 0.0; qs = []
    for k in range(400):
        tau = float(drv.step(np.float64(400 * (1.5 * (k > 50) - q) - 3 * qd), np.float64(qd), dt))
        qd += dt * (tau - 2.94 * np.sin(q) - 0.05 * qd) / J; q += dt * qd; qs.append(q)
    out[name] = np.array(qs)
diff = np.degrees(np.abs(out["GEM"] - out["motorsim"]).max())
print(f"  1.5 rad step: max difference {diff:.2e} deg")
check("GEM as the plant gives the same joint motion", diff < 1e-6)

try:
    import mujoco
    from motorsim.mujoco_adapter import MujocoFOCJoints
    xml = """<mujoco><option timestep="0.001"/><worldbody><body><joint name="j" type="hinge" axis="0 1 0"/>
    <inertial pos="0 0 -0.15" mass="2" diaginertia="1e-4 1e-4 1e-4"/></body></worldbody></mujoco>"""
    mdl = mujoco.MjModel.from_xml_string(xml); dat = mujoco.MjData(mdl)
    act = MujocoFOCJoints(mdl, ["j"], m, d, plant=GemPlant(g2))
    for k in range(300):
        act.position(dat, 1.0, 400.0, 3.0); mujoco.mj_step(mdl, dat)
    print(f"  GEM motor inside MuJoCo: knee at {np.degrees(dat.qpos[0]):.1f} deg after 0.3 s (target 57.3)")
    check("GEM motor runs inside MuJoCo through the adapter", abs(dat.qpos[0] - 1.0) < 0.1)
except ImportError:
    print("  (mujoco not installed here: MuJoCo part skipped)")
done()
