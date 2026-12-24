# 20. Actuators in sim-to-real learning

*Level: PhD. Needs: chapters 14, 17 and 19. Code: [`code/ch20_learned.py`](code/ch20_learned.py).*

## Four strategies

| strategy | example | what it needs | risk |
|---|---|---|---|
| physics model + limits | Tan et al. 2018 (DC motor, back-EMF, nonlinear torque-current); Tao et al. 2026 (voltage envelope with $`v_d`$) | motor constants, drive behaviour | missing effects (friction, firmware) |
| identified effective model | PACE (armature, damping, friction, bias, delay; no dynamics randomization) | encoder data on the robot | identifiability (chapter 19) |
| learned actuator model | Hwangbo et al. 2019 actuator network for ANYmal; Isaac Lab `ActuatorNetMLP/LSTM` | data covering the operating range, torque labels or trajectory loss | extrapolation |
| randomization | ranges over gains, delays, friction, strength | nothing specific | conservative policies; covers what you think of |

They combine: a physics core with identified parameters and small randomization around them is common.

## Learned models extrapolate badly; physics extrapolates by construction

The demo trains an actuator-network stand-in (random tanh features with ridge regression, inputs: four steps of PD error
and speed) on slow chirps (0.5–4 Hz, 0.3 rad, up to 12.2 rad/s, never near the voltage limit). The "real" actuator is
the full FOC drive.

| test | learned | physics (FOC envelope) |
|---|---|---|
| held-out slow chirp | 0.01 N m RMSE | 0.02 N m |
| fast 1.5 rad step (up to 43.5 rad/s) | **24.68 N m** | **0.44 N m** |

Trained again with fast steps of other sizes in the data, the same network gets **0.39 N m** on the 1.5 rad step.
**Coverage, not the network, was the problem.** The lesson for actuator networks: the training data must include the
speeds and torques the policy will use, and a policy that learns to go faster leaves its own training distribution.
A physics core (envelope) with a learned residual keeps the limits right outside the data.

## What the actuator model must give a policy
1. **The torque limits it will meet**, speed-dependent near top speed (chapter 9). Too optimistic limits teach motions
   the robot cannot do; too pessimistic limits waste performance (the speed gains of Tao et al.).
2. **The timing**: PD rate, communication delay, speed filtering (chapter 14).
3. **Back-drivability and friction** where the policy relies on compliance.
4. **Energy**: a copper-loss term $`(\tau/(N K_m))^2`$ per joint gives an energy reward with motor physics (PACE's
   Eq. 12; for ANYmal the project reads $`R/(r k_i)^2 \approx 0.019`$ W/(N m)² from the paper's figure, see
   `pace_reproduction_plan.md` (robot_world, not published)).
5. **Temperature**, for long tasks (Disney's Olaf work feeds temperatures to the policy).

## Open questions (chapter 22)
- How much identified detail transfers across robots of one type (same motors, different units)?
- When does a policy trained with an envelope exploit its exact shape, and how robust is it to the drive's saturation
  strategy (chapter 8: 16.64 vs 14.59 N m at the same speed)?
- Does the energy reward need the bus (regeneration) as well as copper loss?

## Mirror

| idea | project code | result |
|---|---|---|
| PACE vs actuator network | authors' saved ANYmal simulations, scored in `pace_reproduction_plan.md` (robot_world, not published) | against the real angles: PACE 0.91°, actuator network 1.91°, no model 11.59° (fitted data, not new motion); our replays: authors' fit 1.13°, Isaac LSTM 1.71° |
| policy with each actuator model, cross-tested | planned 4×5 table (`pace_reproduction_plan.md` (robot_world, not published), experiment 5) | not run yet |
