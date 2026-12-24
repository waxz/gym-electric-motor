# 10. Transmissions: ratio, inertia, backlash

*Level: intermediate. Needs: chapter 2. Code: [`code/ch10_gearbox.py`](code/ch10_gearbox.py).*

## What a gear ratio $`N`$ does
- Torque at the joint: $`N`$ times the motor torque (times efficiency).
- Speed at the joint: $`1/N`$ of the motor speed.
- **Reflected inertia**: the rotor seen from the joint is $`N^2 J_r`$. This is the **armature** term in MuJoCo
  (`armature`) and Isaac (`armature`), and one of PACE's identified parameters.
- Friction of the motor and gear, seen from the joint, also grows with $`N`$.

## The best ratio for acceleration

A torque-limited motor accelerates a load $`J_L`$ fastest when $`N^2 J_r = J_L`$, i.e. $`N^* = \sqrt{J_L/J_r}`$, **inertia
matching**. Demo: $`J_L`$ = 0.02, $`J_r`$ = 1e-4 → $`N^*`$ = 14.1. At $`N`$ = 50 the armature is 93 % of the total and the
load accelerates at 741 rad/s² instead of the peak. Legged robots usually choose $`N`$ below $`N^*`$ (6–10, "quasi-direct
drive"): they give up some acceleration to stay back-drivable and to soften impacts (chapter 13).

## Efficiency and back-driving

Gears lose torque to friction in both directions: typical forward efficiency 0.9, backward lower (planetary about
0.88, harmonic drive about 0.6; illustrative, not measured here). A worm gear with backward efficiency 0 is
self-locking: it holds a load with no power but cannot be pushed back. Back-drivability is what lets a leg feel the
ground through motor current (chapter 14).

## Backlash

A gap between teeth lets the motor turn a little without moving the joint. The demo puts a 0.5° gap between a rotor
(armature 0.0081) and a load (0.02), and closes a PD loop:

- **feedback from the load side**: the loop "hunts", a limit cycle of 42° peak-to-peak with these gains;
- **feedback from the motor side**: the motor settles, and the load rattles inside the gap (0.14°) with a static
  error of 0.18°, within half the gap.

That is why drives close the fast loop on the motor encoder and treat the joint encoder as a slow correction.
MuJoCo can model backlash with two joints and a limit (its dcmotor note, chapter 18); most RL simulators randomize it
(Disney's bipedal character randomizes backlash per episode).

## Gear types in robots

| type | ratio per stage | backlash | back-drivable | where |
|---|---|---|---|---|
| planetary | 3–10 | small–medium | yes at low ratio | QDD legs (Mini Cheetah style), many quadrupeds |
| harmonic (strain wave) | 30–160 | ~0 | poorly | arms, many humanoids |
| cycloidal | 10–100 | small | moderately | arms, some humanoids |
| belt / cable | 1–5 | 0 (compliant) | yes | moving the motor up the leg |
| ball / roller screw | linear | small | depends on lead | linear actuators, newer humanoid legs |
