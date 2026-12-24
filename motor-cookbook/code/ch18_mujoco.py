"""Chapter 18: motor models in MuJoCo. (1) MuJoCo's own dcmotor actuator against the DC formula. (2) motorsim's FOC
drive on a MuJoCo joint, against the same joint integrated by hand (chapter 17)."""
import numpy as np

from common import check, done, header

try:
    import mujoco
except ImportError:
    print("skipped: mujoco is not installed"); raise SystemExit(0)
from motorsim import FOCDrive, example_qdd, pd_torque
from motorsim.mujoco_adapter import MujocoFOCJoints

print(f"  MuJoCo {mujoco.__version__}")
header("MuJoCo dcmotor (stateless): torque = clip(K/R (v - K w)) at the joint")
K, R, N = 0.1, 0.25, 9.0
xml = f"""<mujoco><option timestep="0.001" gravity="0 0 0"/><worldbody><body><joint name="j" type="hinge"/>
<geom size=".05" mass="1"/></body></worldbody><actuator><dcmotor joint="j" gear="{N}" resistance="{R}"
motorconst="{K} {K}" input="voltage"/></actuator></mujoco>"""
try:
    mm = mujoco.MjModel.from_xml_string(xml)
except ValueError as e:
    print(f"skipped: this MuJoCo has no dcmotor actuator ({e})"); raise SystemExit(0)
dd = mujoco.MjData(mm)
worst = 0.0
for v, w in [(10.0, 0.0), (24.0, 3.0), (48.0, 40.0), (-12.0, 10.0)]:
    dd.ctrl[0], dd.qvel[0] = v, w
    mujoco.mj_forward(mm, dd)
    expect = N * K / R * (v - K * N * w)           # motor speed = N * joint speed; joint torque = N * motor torque
    worst = max(worst, abs(dd.qfrc_actuator[0] - expect))
    print(f"  v {v:6.1f} V, joint w {w:5.1f} rad/s: MuJoCo {dd.qfrc_actuator[0]:9.3f} N m, formula {expect:9.3f}")
check("dcmotor follows the DC formula with gear N on speed and torque", worst < 1e-6, f"worst {worst:.2e}")

header("motorsim FOC drive on a MuJoCo pendulum")
m, d = example_qdd()
b_j = 0.05
# a 2 kg link with its centre of mass 0.15 m below the knee (I about the knee = 2 * 0.15^2 + 1e-4)
xml = f"""<mujoco><option timestep="0.001" gravity="0 0 -9.81" integrator="Euler"/><worldbody>
<body><joint name="knee" type="hinge" axis="0 1 0" damping="{b_j}"/>
<inertial pos="0 0 -0.15" mass="2" diaginertia="0.0001 0.0001 0.0001"/></body></worldbody></mujoco>"""
model = mujoco.MjModel.from_xml_string(xml)
data = mujoco.MjData(model)
J_link = float(2 * 0.15**2 + 1e-4)
drv = MujocoFOCJoints(model, ["knee"], m, d)
print(f"  armature added by the adapter: {model.dof_armature[0]:.4f} kg m^2 (N^2 Jr); link {J_link:.4f}")
ref = lambda t: 1.5 * (t > 0.05)
kp, kd = 400.0, 3.0
qs = []
for k in range(600):
    drv.position(data, ref(k * 1e-3), kp, kd)
    mujoco.mj_step(model, data)
    qs.append(data.qpos[0])
qs = np.array(qs)
# the same system by hand, MuJoCo's Euler: qd += dt * qdd (damping implicit in MuJoCo's Euler), q += dt * qd
J = J_link + d.N**2 * m.Jr
drive = FOCDrive(m, d, np.zeros(()))
q = qd = 0.0; qh = []
dt = 1e-3
for k in range(600):
    tau = float(drive.step(np.float64(pd_torque(ref(k * dt), 0.0, 0.0, q, qd, kp, kd)), np.float64(qd), dt))
    qdd = (tau + 2 * 9.81 * 0.15 * -np.sin(q) - b_j * qd) / (J + dt * b_j)    # implicit damping like MuJoCo Euler
    qd += dt * qdd; q += dt * qd; qh.append(q)
err = np.degrees(np.abs(qs - np.array(qh)).max())
print(f"  1.5 rad step: MuJoCo final {np.degrees(qs[-1]):.2f} deg, by hand {np.degrees(qh[-1]):.2f} deg; max diff {err:.4f} deg")
check("the MuJoCo adapter reproduces the hand-integrated joint", err < 0.05)
done()
