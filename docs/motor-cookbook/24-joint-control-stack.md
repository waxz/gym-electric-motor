# 24. The joint control stack: current, position, MIT mode, impedance, compliance, force

*Level: intermediate to advanced. Needs: chapters 8, 10, 11, 14. Code: the C++ core in the gym-electric-motor fork
(`cpp/include/gem/joint_control.hpp`, tests in `cpp/tests/test_joint_control.cpp`, examples
`cpp/examples/joint_control_demo.cpp` and `joint_control_traces.cpp`); figures and checks by
[`code/ch24_joint_control.py`](code/ch24_joint_control.py) (runs inside the fork, or with `GEM_CPP_DIR`).*

Chapter 14 introduced joint control with a simplified drive. This chapter runs the whole stack on the FOC model: a
20 kHz current loop, a 1 kHz joint controller, and interaction controllers above it, on one QDD joint (48 V motor, 9:1
gear, 0.02 kg m² link, a 2.94 N m gravity load, viscous 0.05 N m s/rad and Coulomb 0.2 N m friction).

## 1. The layers

```
outer (1 kHz):  compliance (admittance) | impedance | force        <- interaction torque (F/T sensor or estimate), encoder
middle (1 kHz): cascade position (P -> velocity PI) | MIT mode (kp, kd, q*, dq*, tau_ff)
inner (20 kHz): FOC current loop                                    <- phase currents, rotor angle
plant:          PMSM -> gear -> link (inertia, gravity, friction) -> environment (wall, external torque)
```

Every joint controller returns a joint torque; the bench turns it into $`i_q^* = \tau/(N k_t \eta)`$ for the current loop.
The rates are separated by more than a decade: the current loop settles in 0.25 ms (chapter 8), so from the joint
controller's point of view the drive is a torque source with a small delay (chapter 14).

| layer | law | what it needs | typical use |
|---|---|---|---|
| current (FOC) | PI in dq, decoupling, voltage limit | phase currents, rotor angle | always, inside the drive |
| cascade position | $`v^* = \dot q^* + k_p(q^*-q)`$; $`\tau = k_v(v^*-\dot q) + k_i\!\int(v^*-\dot q)`$ | encoder | stiff positioning, industrial servos |
| MIT mode | $`\tau = k_p(q^*-q) + k_d(\dot q^*-\dot q) + \tau_{ff}`$, gains per command | encoder | QDD legged robots: the policy sends $`q^*`$, gains and $`\tau_{ff}`$ |
| impedance | $`\tau = K(q^*-q) + D(\dot q^*-\dot q) + \hat g(q) + \hat f(\dot q) + \hat M\ddot q^*`$ | encoder, a plant model | render a chosen stiffness and damping to the environment |
| compliance (admittance) | $`M_a\ddot x + D_a\dot x + K_a(x-q^*) = \tau_{ext}`$; a stiff inner loop tracks $`x`$ | interaction torque sensor | stiff, geared joints that must yield (arms, exoskeletons) |
| force | $`\tau = \tau_d + k_f(\tau_d - \tau_m) + k_i\!\int(\tau_d-\tau_m) - k_d\dot q + \hat g(q)`$ | interaction torque sensor (or estimate) | pressing, polishing, contact tasks |

MIT mode is impedance control without the model terms: the same spring and damper, but gravity and friction act on
top. Admittance and impedance are duals: impedance measures motion and outputs force, admittance measures force and
outputs motion, so impedance suits transparent (low-friction, QDD) joints and admittance suits stiff, high-friction
joints with a good torque sensor.

## 2. Position step

![Position step: angle, torque command and the inner current loop](figures/joint_step.png)

A step from 0 to 0.5 rad. The cascade ends 1 mrad from the target (its integral removes the gravity error), impedance
control 0.02 mrad (gravity compensated by the model), and MIT mode sags by 30.9 mrad: the uncompensated gravity torque
divided by $`k_p`$ ($`g\sin q/k_p`$ = 35.2 mrad), less what the 0.2 N m Coulomb friction holds ((1.41 − 0.2)/40 = 30.2 mrad). The right panel shows the two rates: the current reference changes every
1 ms and the FOC loop follows each step within a fraction of a millisecond (mean tracking error 0.29 A).

## 3. A push: how each mode yields

![Holding 0.5 rad under a 2 N m push](figures/joint_push.png)

| mode | yields under 2 N m | why |
|---|---|---|
| cascade position | 0.1 mrad | the velocity integral rejects the push |
| MIT mode, $`k_p`$ 40 | 44.9 mrad (and a 32 mrad gravity sag before) | (2 − 0.2 friction) / 40 |
| impedance, K 40 | 50.0 mrad | 2/K: friction and gravity compensated, the environment feels K |
| compliance, $`K_a`$ 20 | 100.1 mrad | 2/$`K_a`$, with the virtual mass-spring-damper's slower response |

## 4. Rendered stiffness

![Deflection against external torque: MIT gains, and MIT vs impedance under gravity](figures/joint_stiffness.png)

Under a slow ramp of external torque, MIT mode renders exactly its gain: 20.0, 40.0 and 80.0 N m/rad for $`k_p`$ = 20,
40, 80. Under gravity (right), MIT starts from a sag and impedance starts at $`q^*`$; both have the same slope, $`1/K`$.

## 5. Force control and its limits

![Force control against walls of different stiffness, and the stiff-wall limit](figures/joint_force.png)

The joint starts in free space, accelerates into a wall at 0.3 rad and must press with 5 N m. With damping $`k_d`$ = 1.5
N m s/rad it holds 5.000 N m on walls of 500, 2,000 and 10,000 N m/rad after the impact bounces. Two lessons:

- **Stiff contact limits a sampled force loop.** With $`k_d`$ = 0.6 the 10,000 N m/rad wall turns into a limit cycle at
  1 kHz (contact lost and regained, peaks near 100 N m, std 7.8 N m); the same gains at 4 kHz settle. A stiffer
  environment raises the force-loop gain; more damping, a lower proportional force gain or a faster loop restore the
  margin.
- **Sensorless force is biased.** Estimating the interaction torque from current ($`N k_t i_q`$) includes everything the
  motor carries: the joint settles at 4.125 N m instead of 5, short by the gravity torque at the wall
  ($`2.94\sin 0.3`$ = 0.87 N m). Use a force/torque sensor, or subtract the model from the estimate.

## 6. Recipes

1. **Choose by the joint.** Transparent QDD joints: MIT mode or impedance (sensorless works if the model is good).
   Geared, high-friction joints: a torque sensor and admittance or force control.
2. **Compensate what you know.** Gravity and friction feed-forward turn MIT mode into impedance control; without them
   the rendered behaviour includes the robot's own dynamics.
3. **Separate the rates.** Current loop ≥ 10× the joint loop; joint loop ≥ 10× the interaction bandwidth.
4. **Design force control for the stiffest contact** you expect: check damping and loop rate against it.
5. **Test the controller where it will run.** Implement `gem::JointController` (or `gem::CurrentController` for the
   drive) and run it in `JointBench` with the sensor delays of chapter 23.

## Mirror

| idea | project code | result |
|---|---|---|
| MIT mode, impedance | PACE and Isaac Lab PD actuators; `real2sim/actuator.py` IdealPD (robot_world) | the policy-level torque law; checked here against theory |
| interaction control | fork `cpp/include/gem/joint_control.hpp` | all modes checked in `test_joint_control` and here |
| sensor delays under joint control | fork `SensorModel` delays (chapter 23) | not yet combined in a test |
