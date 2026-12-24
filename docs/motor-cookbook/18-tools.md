# 18. Tools: gym-electric-motor, MuJoCo, Isaac Lab, and motorsim

*Level: advanced. Needs: chapter 17. Code: [`code/motorsim/`](code/motorsim/), [`code/ch18_gem.py`](code/ch18_gem.py),
[`code/ch18_mujoco.py`](code/ch18_mujoco.py), [`code/ch18_isaac.py`](code/ch18_isaac.py).*

## The landscape

| tool | what it simulates | batching | fit for robot joints |
|---|---|---|---|
| **gym-electric-motor (GEM)** 3.0.3 | supply → converter → motor (DC, PMSM, SynRM, induction, EESM, six-phase) → mechanical load, as a Gymnasium env; ODE solvers (Euler, scipy) at 1e-4 s; reference generators, rewards, classic and MPC controllers | none (one numpy instance) | electrical drive research; good reference equations |
| **MuJoCo `dcmotor`** (MuJoCo ≥ 4.1) | DC-motor actuator: stateless $`\tau = K/R\,(v - K\omega)`$ or with current state, current and voltage limits, gear, cogging, LuGre, thermal state, built-in PID | MJX / MuJoCo Warp | DC-equivalent; no dq, no FOC voltage ellipse |
| **Isaac Lab actuators** | `IdealPD`, `DCMotor` (linear torque-speed clip), `DelayedPD`, `ActuatorNetMLP/LSTM` | GPU | standard for RL; DCMotor is the R-only line |
| **PACE** | ideal PD + armature, viscous, Coulomb, bias, delay (identified) | GPU (Isaac) | identified effective model, no electrical state |
| Simscape Electrical, PLECS | switching-level drives | – | drive design, not robot learning |
| **motorsim** (this book) | FOC current loop + dq PMSM + gear, and the quasi-static FOC envelope | numpy or torch, any batch | joint drives in MuJoCo, Isaac Lab, or with GEM as the plant |

## Evaluating GEM for robot simulation

**What it does well.** Clean, documented motor equations for many machine types; a converter and supply chain; GEM's
DC motor agrees with an independent scipy integration to 2e-8 rad/s and 3e-7 A (this chapter's setup), and its PMSM
equations equal motorsim's at 1,000 random states (relative 1.6e-12, float rounding) with identical torque.

**What it is not built for.**
1. **The environment owns the mechanics.** The motor's shaft is driven by GEM's own `MechanicalLoad` (polynomial
   load, constant or external speed). A robot simulator must own the joint instead.
2. **One instance, numpy, per-object calls.** No batch dimension; 4,096 robots × 12 joints would be 49,152 Python
   objects stepped one by one.
3. **Gymnasium is a hard dependency.** `gym_electric_motor/__init__.py` imports gymnasium and registers environments,
   and `physical_systems.py` uses gymnasium spaces; you cannot import the motor classes without it installed.
4. **Termination on limits.** The current-control environments stop the episode when a limit is exceeded (a 50 %
   duty step on the DC motor ends the episode: about 1,900 A into 16 mΩ). Robot code wants saturation, not termination.
5. **For FOC tests at the control step** (chapter 8, last section): no computation delay unless `DeadTimeProcessor`
   is added; voltage held constant in dq over a step (so angle-compensation bugs are invisible); and a **bug in 3.0.3**:
   `MechanicalLoad` shallow-copies its default initializer, so `ConstantSpeedLoad` instances share the nested `states`
   dict and a load with `omega_fixed=0` created after one with 300 rad/s runs at 300 rad/s. Workaround: pass
   `load_initializer={"states": {"omega": w}}`. Fixed (deep copy, with regression tests) on the fork's branch
   `fix/load-initializer-and-deps`, which also adds `examples/foc_test_bench/`.

**How to run GEM without its Gymnasium environment.** Keep gymnasium installed (an import-time dependency) but use only
the motor object: `electrical_ode(state, u_dq, omega)` and `torque(currents)`. They are pure numpy functions of the
state, voltage and an **externally given speed**, which is exactly the co-simulation interface a robot simulator needs.
[`motorsim/gem_bridge.py`](code/motorsim/gem_bridge.py) wraps them as a plant:

```python
from gym_electric_motor.physical_systems.electric_motors import PermanentMagnetSynchronousMotor
from motorsim import FOCDrive, example_qdd
from motorsim.gem_bridge import GemPlant
m, d = example_qdd()
gem = PermanentMagnetSynchronousMotor(motor_parameter=dict(p=m.p, r_s=m.Rs, l_d=m.Ld, l_q=m.Lq, psi_p=m.psi, j_rotor=m.Jr))
drive = FOCDrive(m, d, np.zeros(()), plant=GemPlant(gem))     # GEM motor, motorsim FOC
tau_joint = drive.step(tau_ref, joint_speed, dt)              # call once per physics step
```

Checked: with GEM as the plant, a 1.5 rad joint step differs from motorsim's own plant by 3e-15°, and the GEM motor
drives a MuJoCo knee through the MuJoCo adapter. **Verdict:** use GEM as a *reference and oracle* (equations, other
machine types, drive-control research), and use a batched implementation of the same equations (motorsim, or your own)
inside MuJoCo and Isaac. Vendoring GEM's few motor equations is easier than removing gymnasium from the package.

## motorsim: one model, three simulators

Design rules:
- **Simulator-independent core** ([`foc.py`](code/motorsim/foc.py), [`control.py`](code/motorsim/control.py)): plain
  arithmetic on numpy arrays or torch tensors of any batch shape (a tiny shim in [`xp.py`](code/motorsim/xp.py)); the
  numpy and torch backends agree to 6e-14 N m.
- **Co-simulation interface**: `step(tau_ref, joint_speed, dt) -> joint_torque`, run once per physics step; inside, the
  FOC loop runs `round(dt · f_pwm)` periods with the speed frozen (chapter 17 shows this costs nothing).
- **Rotor inertia goes to the physics engine** as armature $`N^2J_r`$; joint friction stays the engine's.
- **Pluggable plant**: `DqPlant` (built-in) or `GemPlant` (GEM's motor), same interface.

**MuJoCo** ([`mujoco_adapter.py`](code/motorsim/mujoco_adapter.py)): writes torques to `qfrc_applied` (no MJCF changes)
and adds the armature. Checked: a MuJoCo knee with the adapter reproduces a hand-integrated joint exactly (0.0000°).

```python
act = MujocoFOCJoints(model, ["LF_KFE", ...], motor, drive)   # adds N^2 Jr to dof_armature
while ...:
    act.position(data, q_ref, kp, kd)      # PD -> FOC -> qfrc_applied
    mujoco.mj_step(model, data)
```

**Isaac Lab** ([`isaac_adapter.py`](code/motorsim/isaac_adapter.py)): `FOCActuatorCfg` (full drive) and
`FOCEnvelopeActuatorCfg` (L2b), drop-in replacements for `IdealPDActuatorCfg`/`DCMotorCfg` in an `ArticulationCfg`:

```python
actuators={"legs": FOCEnvelopeActuatorCfg(joint_names_expr=[".*"], stiffness=..., damping=...,
                                          armature=9**2 * 1e-4, gear_ratio=9.0, Vdc=48.0, ...)}
```

Checked headless through Isaac Lab's actuator API (`compute()` with `ArticulationActions` on the GPU): float32 output
equals the numpy drive within 8e-5 N m, `reset(env_ids)` clears only those robots, and the envelope actuator equals the
formula. **Not yet checked: a full Isaac Sim scene** with an articulation using these actuators.

**MuJoCo's own `dcmotor`**: checked in MuJoCo 4.1.0 that the stateless voltage-input motor with `gear` follows
$`N K/R\,(v - K N\omega)`$ to 1e-14. It is the right choice for DC-equivalent modelling in pure MuJoCo; for FOC, set
`input` to a current or torque command and use motorsim's envelope, or use motorsim directly.

## Cost on a GPU (4096 robots × 12 joints, float32, RTX 3070, eager PyTorch)

| model | per physics step |
|---|---|
| full FOC drive, 2.5 ms step (50 PWM periods) | 51–92 ms |
| full FOC drive, 5 ms step (100 periods) | 102–187 ms |
| quasi-static envelope | 0.22–0.43 ms |

(Ranges over two runs; the GPU was shared.) The full drive is launch-bound: about 50 small kernels per PWM period. A CUDA
graph of the 5 ms step ran in 15.6 ms, but motorsim must first update its state in place to be captured correctly;
until then, **train with the envelope and validate with the full drive**, which is also what chapter 17 recommends.

## Writing GEM's motor simulation in C++

*Code: [`code/cpp/`](code/cpp/) (header-only `gemcpp/pmsm.hpp`, a C API, a benchmark) and
[`code/ch18_cpp.py`](code/ch18_cpp.py) (builds it with CMake, checks it, times it).*

**What to port, and what not.** GEM has two halves. The *physical system* (supply → converter → motor → load, an ODE
step per control period) is numerical and worth porting. The *environment* (Gymnasium API, reference generators,
rewards, constraints, plots) is glue; keep it in Python and let it call the C++ core.

**Proof of concept.** About 150 lines of C++17 with no dependencies: GEM's PMSM equations (L_d ≠ L_q), the averaged
B6 inverter with the voltage held in dq (as GEM) or in abc (as a real inverter), GEM's `ConstantSpeedLoad` and
`PolynomialStaticLoad`, the one-period computation delay (GEM's `DeadTimeProcessor`), and the FOC controller of
chapter 8. One `step()` = one control period. The motors are batched as structure-of-arrays; the step loop allocates
nothing.

| check | result |
|---|---|
| C++ vs motorsim, 18 cases (2 inverter models × 3 angle advances × 3 speeds) | 3.5e-12 A (rounding) |
| C++ vs gym-electric-motor 3.0.3, FOC bench at 0 and 300 rad/s | 4.2e-5 A and 3.3e-4 A (GEM uses scipy's adaptive solver; motorsim agrees with GEM to the same numbers) |
| one motor, per control period | **68–82 ns** (GEM about 190 µs; motorsim 35–38 µs) |
| 4096 robots × 12 joints, 8 threads, per control period | 1.1–6 ms (noisy: other jobs were using the machine, load average 12 on 12 cores) |

**Design choices**

| question | recommendation | why |
|---|---|---|
| language level | header-only C++17, `double`; a template on the scalar later (float, autodiff) | runs anywhere: Python extension, MuJoCo plugin, firmware test harness |
| memory layout | structure of arrays, fixed size, no allocation in `step` | batches vectorize and parallelize; deterministic timing |
| controller | separate from the plant, behind a small C interface | the same harness can run the drive's own C firmware code |
| integration | fixed RK4 substeps per period (exact enough: 3e-4 A vs GEM at ω_e·T_s = 0.21); offer an exact 2×2 discretization for constant speed; event-based sub-intervals for finite (switching) converters, as GEM's `switching_times` | GEM calls an adaptive scipy solver every step, which is most of its cost |
| OpenMP | only above a few thousand motors | an OpenMP region costs about 0.5 µs even with `if(false)`: it made one motor 10× slower here |
| bindings | C API now (ctypes, tested); pybind11 or nanobind for a GEM-compatible `PhysicalSystem` (`simulate`, `reset`, limits, normalization) | keeps GEM's environments and 1,231 tests usable as the oracle |
| verification | golden trajectories from GEM for every motor × converter × load; motorsim; energy balance | the port is only trustworthy where it is compared |

**Where C++ pays off, and where it does not**

- **Pays off:** long single-motor runs (thermal, hours of motor time: 1 h at 20 kHz is 72 M periods, about 5 s in
  C++, 45 min in motorsim, about 4 h in GEM); parameter identification on the real 10 kHz Tytan data (chapter 19),
  where thousands of candidate parameter sets × 250,000 samples is about 10⁹ motor-steps (about a minute in C++);
  firmware-in-the-loop tests; a native **MuJoCo actuator plugin** that runs the drive at the PWM rate inside
  `mj_step` without Python.
- **Does not pay off:** RL training with 4,096 robots. On the CPU the batch costs the same order as eager PyTorch on
  the GPU (chapter 18 above: 102–187 ms per 5 ms step; here about 110–600 ms with 100 periods per step), and the
  data would have to cross to the GPU every step. For Isaac, the same equations belong in one fused GPU kernel (CUDA
  or Warp, all PWM periods of a physics step in one launch); the header could be written `__host__ __device__` for
  that. Not built or measured here.

**Scope of a full port (rough estimate, not measured).** GEM's physical systems cover 10 motor types (DC
variants, PMSM, SynRM, EESM, SCIM, DFIM, six-phase), 10 converter classes (continuous and finite), voltage supplies
with internal resistance, loads, random parameter and state initialization, and limit handling. Ported to the same
standard (golden-trajectory tests per combination, bindings), that is a few thousand lines and several weeks. The PMSM
path shown here is the part this project uses.

**Recommended order.** (1) Keep this PMSM core; add the exact discretization and the GEM-compatible Python
`PhysicalSystem` binding, and run GEM's own tests against it. (2) Add the MuJoCo actuator plugin. (3) Port further
motor types only when a project needs them. (4) For GPU training, a fused kernel, measured against chapter 18's
PyTorch numbers.
