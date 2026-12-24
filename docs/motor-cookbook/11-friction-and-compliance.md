# 11. Friction and compliance

*Level: intermediate +. Needs: chapter 10. Code: [`code/ch11_friction.py`](code/ch11_friction.py).*

## Friction models, simplest first

1. **Viscous** $`b\,\omega`$ (MuJoCo/Isaac `damping`).
2. **Coulomb** $`f_c\,\mathrm{sign}(\omega)`$ (MuJoCo `frictionloss`, Isaac joint friction).
3. **Stribeck**: a higher static level $`f_s`$ that drops to $`f_c`$ over a speed $`v_s`$:
   $`f(\omega) = \mathrm{sign}(\omega)\,[f_c + (f_s - f_c)\,e^{-(\omega/v_s)^2}] + b\,\omega`$.
4. **LuGre**: a bristle state $`z`$ that gives pre-sliding (spring-like) behaviour and the Stribeck curve in steady state
   (demo: matches within 1e-3 N m). MuJoCo's dcmotor supports it.

## Identify from constant-speed runs

Run the joint at a set of constant speeds and record the torque needed: each run gives one point on $`f(\omega)`$. The
demo fits all four Stribeck parameters to 30 noisy points and recovers each within 10 %. Fitting only Coulomb +
viscous above 0.3 rad/s gives $`f_c`$ = 1.008, $`b`$ = 0.300, correct but blind to the static peak (1.5 N m) that matters at
start-up and in stance.

## The smooth-sign trap

Simulators and fits often replace $`\mathrm{sign}(\omega)`$ with $`\tanh(\omega/\epsilon)`$ to stay differentiable. With
$`\epsilon`$ = 0.05 rad/s, only 76 % of the friction acts at 0.05 rad/s and 20 % at 0.01 rad/s, which is the speed range
of a standing robot's joints. [`real2sim/sea.py`](https://github.com/waxz/robot_world/blob/main/real2sim/sea.py) uses $`\epsilon`$ = 0.05. A friction value fitted
with one $`\epsilon`$ is not the same parameter with another.

## Compliance: series-elastic actuators

An SEA puts a spring of stiffness $`k`$ between gear and joint. The spring's deflection measures torque, softens impacts
and stores energy. The price is a resonance: with the output locked, motor-side inertia $`J`$ on the spring oscillates at
$`\sqrt{k/J}/(2\pi)`$. From this project's ANYdrive fit ([`real2sim/sea_params_anydrive_grandtour.json`](https://github.com/waxz/robot_world/blob/main/real2sim/sea_params_anydrive_grandtour.json)):

| joint | $`k`$ (N m/rad) | $`J`$ motor side (kg m²) | locked-output mode |
|---|---|---|---|
| HAA | 1270 | 0.0552 | 24.2 Hz |
| HFE | 1070 | 0.0361 | 27.4 Hz |
| KFE | 1300 | 0.0921 | 18.9 Hz |

At 19–27 Hz these modes are well inside the reach of a 400 Hz joint controller and a 2.5 ms simulator step. **An
SEA cannot be simulated as a rigid joint with a PD law** without losing this mode; [`real2sim/sea.py`](https://github.com/waxz/robot_world/blob/main/real2sim/sea.py)
models it explicitly (motor side, spring, torque controller). PACE's simpler model (armature, damping, friction,
delay) absorbs it into effective values.

## Mirror

| idea | project code | result |
|---|---|---|
| Coulomb + viscous per joint | PACE model, `pace_repro/` | identified; friction poorly determined (pilot S: 0.20 N m RMS error) |
| SEA motor side + spring | `real2sim/sea.py` | fitted on GrandTour torque data; modes above |
| tanh smoothing | `real2sim/sea.py` (ε = 0.05) | the parameter depends on ε; keep ε fixed across fits |
