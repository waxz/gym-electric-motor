# 22. Research directions

*Level: PhD. Needs: the book. These are open questions as we see them, with a first experiment for each; none is
settled here.*

## 1. Which actuator detail does a policy actually use?
Chapter 17 measured model differences on fixed controllers. A policy adapts to its simulator and may exploit the exact
shape of an envelope or a friction model. *Experiment:* train with L1, L2, L2b and L3 (chapter 17) and cross-test each
policy on all four and on the robot; compare tracking, falls and energy. This is the actuator version of the planned
4×5 table in `pace_reproduction_plan.md` (robot_world, not published).

## 2. Identifiability by design
Delay, armature and damping trade (chapter 19, case 6). *Experiment:* compute the Fisher information of the parameters
for candidate excitations (chirp ranges, steps, multisines) on the hung robot, and choose the excitation that makes the
needed parameters observable within the safety limits. Report confidence intervals, not only the best fit.

## 3. Physics cores with learned residuals
Learned actuator models fail outside their data (chapter 20: 24.7 N m vs 0.44 N m). *Experiment:* an envelope + PD +
delay core with a small residual network on [error, speed, current] histories; test on speeds above the training range.
Ask whether the residual stays bounded and whether policies trained with it transfer better than with PACE alone.

## 4. Fast, batched, differentiable drives
The full FOC drive costs 51–92 ms per step for 4,096×12 joints in eager PyTorch (chapter 18). *Experiment:* in-place
state and CUDA graphs, or a fused Warp/Triton kernel, or an exact discrete-time solution of the linear dq dynamics per
physics step (no PWM sub-steps). Then gradients through the drive for identification (MJX-style, Kovalev et al.).

## 5. Thermal-aware and energy-aware control
Heat limits standing and long missions (chapter 12) but our data have no temperatures. *Experiment:* log winding
temperature (or estimate it with a two-node model from current), add it to the simulator, and test whether policies
with an energy reward based on copper loss $`(\tau/(NK_m))^2`$ run cooler on the robot. Include regeneration on the bus.

## 6. Envelope-aware gait and command design
Tao et al. raised a quadruped's top speed by modelling the electrical envelope and scheduling commands. *Experiment:*
for ANYmal's SEAs and a QDD robot, find which joint hits the voltage limit first at speed and whether the gait can shift
load away from it.

## 7. Transfer across units of one robot type
PACE found HFE armature about twice as high on ANYmal's left legs as on the right, for motors of the same type
(`pace_reproduction_plan.md` (robot_world, not published)). *Experiment:* identify the same robot type on
several units (or after maintenance) and separate unit-specific from type-specific parameters; decide which belong in
randomization.

## How to do this research here
1. Read the chapter, then write the plan with the chapter's demo as the first test (the project's research workflow).
2. Reproduce one published actuator result before extending it, or mark it "quoted, not reproduced".
3. Every new number goes through a self-checking script; every surprise becomes a case study (chapter 21).
