# The motor cookbook

*This copy lives in the gym-electric-motor fork (`docs/motor-cookbook/`, published on GitHub Pages), next to the package it uses (`src/`) and the C++ core (`cpp/`). The
original is in [waxz/robot_world](https://github.com/waxz/robot_world/tree/main/motor-cookbook), whose project code
the Mirror tables refer to. Data: [`data/README.md`](data/README.md).*

How electric motors in robot joints work, how to drive them, and how to simulate them: electrical, mechanical and
control, from "what is back-EMF?" to identifying actuators for sim-to-real. 24 chapters, beginner to PhD level.

**How it differs from a textbook**
- **Everything runs.** Every number quoted from the book's own code is printed by a program in [`code/`](code/), and
  each program checks its own claims. Run `python code/run_all.py`.
- **A reusable simulator.** [`code/motorsim/`](code/motorsim/) is a small, tested model of a brushless joint drive (FOC
  current loop, dq motor, gear) that runs on numpy or torch and plugs into **MuJoCo**, **Isaac Lab** and
  **gym-electric-motor** ([chapter 18](18-tools.md)).
- **The question behind it:** *how much of the motor do we need to simulate for a legged robot?* Answered with
  measurements in [chapter 17](17-simulating-a-motor.md): for most of the time, a torque limit; near top speed, the
  voltage envelope; the current loop, almost never.
- **Our own mistakes.** [Chapter 21](21-case-studies.md) collects the actuator mistakes made in this project (PACE
  reproduction, GrandTour real-to-sim) and in writing this book.

## The book and the project mirror each other

```
        theory, guidance                          experiments, project code
   motor-cookbook/  ───────────────►  real2sim/ (actuator, SEA), pace_repro/ (PACE), code/motorsim/
        ▲                                                  │
        └────────── results correct the text ◄─────────────┘
```

Chapters that touch project work end with a **Mirror** table. The rules are in [MIRROR.md](MIRROR.md). Current state,
results and open questions: [PROGRESS.md](PROGRESS.md).

## Chapters

| | | level |
|---|---|---|
| **I** | **Foundations** | |
| 1 | [What a motor is](01-what-a-motor-is.md) | beginner |
| 2 | [The DC motor model](02-dc-motor.md) | beginner |
| 3 | [Datasheets, units and motor constants](03-datasheets.md) | beginner + |
| 4 | [Power electronics: H-bridges and PWM](04-pwm.md) | beginner + |
| **II** | **Brushless motors and FOC** | |
| 5 | [Brushless motors: three phases, dq](05-brushless-and-dq.md) | intermediate |
| 6 | [Inverters and space-vector PWM](06-inverters.md) | intermediate |
| 7 | [Sensors: encoders, current, estimation](07-sensing.md) | intermediate |
| 8 | [Field-oriented control: the current loop](08-foc.md) | intermediate + |
| 9 | [The torque-speed envelope, MTPA, field weakening](09-envelope.md) | advanced |
| **III** | **Mechanics and heat** | |
| 10 | [Transmissions: ratio, inertia, backlash](10-transmissions.md) | intermediate |
| 11 | [Friction and compliance (SEA)](11-friction-and-compliance.md) | intermediate + |
| 12 | [Heat: continuous and peak torque](12-thermal.md) | intermediate |
| **IV** | **Motors in robots** | |
| 13 | [Actuators in robotics: types, working conditions, limits, trends](13-robot-actuators.md) | all |
| 14 | [Joint control: position, impedance, force](14-joint-control.md) | intermediate + |
| 15 | [Sizing a motor and gear for a joint](15-sizing.md) | advanced |
| 16 | [Motor design by scaling](16-motor-design.md) | advanced |
| **V** | **Simulation** | |
| 17 | [Simulating a motor: how much is enough](17-simulating-a-motor.md) | advanced |
| 18 | [Tools: GEM, MuJoCo, Isaac Lab, and motorsim](18-tools.md) | advanced |
| 19 | [Identifying an actuator](19-identification.md) | advanced + |
| 20 | [Actuators in sim-to-real learning](20-sim-to-real.md) | PhD |
| **VI** | **Research** | |
| 21 | [Case studies: what went wrong here](21-case-studies.md) (29 cases) | all |
| 22 | [Research directions](22-research.md) | PhD |
| 23 | [How accurate is an FOC simulator, and how to build one](23-foc-simulator.md) | advanced + |
| 24 | [The joint control stack: current, position, MIT mode, impedance, compliance, force](24-joint-control-stack.md) | intermediate + |
| | [Reading list](READING.md) | |

## Paths
- **One weekend:** 1, 2, 3, 4, 5, then run `code/ch02_dc_motor.py` and `code/ch05_dq.py`.
- **I control a QDD robot:** 2, 5, 8, 10, 13, 14.
- **I must simulate actuators for RL:** 2, 9, 13, 17, 18, 19, 20, 21.
- **I pick a motor for a joint:** 3, 10, 12, 13, 15, 16.
- **My policy works in sim, not on the robot:** 14, 17, 19, 20, 21.
- **I start a PhD on actuation:** all, then 9, 16, 19, 22, and reproduce one published actuator model.

## Run the code

```bash
cd motor-cookbook/code
python run_all.py                       # about 2 minutes; each demo checks itself
# also the GEM and Isaac Lab checks, each in its own environment:
GEM_PYTHON=/path/to/venv-with-gym-electric-motor/bin/python \
ISAAC_PYTHON=/path/to/isaaclab/python python run_all.py
```

The demos need NumPy and SciPy. MuJoCo (chapter 18), gym-electric-motor and Isaac Lab are optional; without them those
demos print `skipped`. On w1: `~/.venv-mujoco4` (numpy, scipy, mujoco 4.1), `~/.venv-isaac` (torch, Isaac Lab).
gym-electric-motor 3.0.3 was installed in a scratch venv for the checks (`uv venv -p 3.12 && uv pip install
gym-electric-motor mujoco`).

## Notation

| symbol | meaning | unit |
|---|---|---|
| $`K`$, $`K_t`$, $`K_e`$ | torque constant, back-EMF constant (equal in SI for a DC motor) | N m/A, V s/rad |
| $`R`$, $`L`$ | resistance, inductance (per phase for three-phase motors) | Ω, H |
| $`p`$, $`\psi`$ | pole pairs, magnet flux linkage amplitude | –, Wb |
| $`i_d, i_q`$, $`v_d, v_q`$ | currents and voltages in the rotor (dq) frame, amplitude-invariant | A, V |
| $`\omega_m`$, $`\omega_e = p\,\omega_m`$ | mechanical and electrical speed | rad/s |
| $`J_r`$, $`N`$ | rotor inertia, gear ratio | kg m², – |
| $`N^2 J_r`$ | reflected rotor inertia = **armature** in MuJoCo and Isaac | kg m² |
| $`V_{dc}`$, $`V_{max}=V_{dc}/\sqrt3`$ | bus voltage, largest dq voltage (SVPWM) | V |
| $`K_m = K_t/\sqrt{R}`$ | motor constant | N m/√W |

**The example motor** used throughout (`code/motorsim/params.py: example_qdd`): 48 V, 14 pole pairs, $`K_t`$ = 0.1 N m/A,
$`R`$ = 0.17 Ω, $`L`$ = 60 µH, $`J_r`$ = 1e-4 kg m², 40 A, 9:1 gear: 36 N m peak and about 46 rad/s no-load at the joint.
It is illustrative, not a product.
