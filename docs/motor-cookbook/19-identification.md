# 19. Identifying an actuator

*Level: advanced +. Needs: chapters 11, 14 and 17. Code: [`code/ch19_ident.py`](code/ch19_ident.py). Project:
`pace_repro/` (robot_world, not published), [`real2sim/ident.py`](https://github.com/waxz/robot_world/blob/main/real2sim/ident.py).*

## Three routes

| route | data | parameters | strengths | weaknesses |
|---|---|---|---|---|
| datasheet | constants | $`K_t`$, $`R`$, $`L`$, $`J_r`$, limits | free | conventions (chapter 3), no friction, no delays |
| bench | motor on a dynamometer or with a known load | all, including friction curves and thermal | clean | per motor; not the robot's wiring and firmware |
| in situ (PACE) | the robot's encoders while it follows chirps, legs in the air | effective armature, damping, friction, bias, delay | the real robot, no extra sensors | effective values, identifiability (below) |

## The PACE idea on one joint

The demo generates "real" data with the full FOC drive, gear friction (viscous 0.15, Coulomb 0.6), a 2 ms communication
delay and encoder-level noise (0.005°), and fits PACE's model (ideal PD, armature, viscous, Coulomb, integer delay) by
least squares, profiling over the delay.

**Rich excitation (chirp 0.2–8 Hz):**

| lag | RMSE | armature | damping | Coulomb |
|---|---|---|---|---|
| 1 ms | 0.060° | 0.0083 | 0.114 | 0.700 |
| **2 ms** | **0.008°** | **0.0081** | **0.147** | **0.610** |
| 3 ms | 0.048° | 0.0079 | 0.178 | 0.520 |

The correct delay stands out well above the noise, and all values are recovered (true: 0.0081, 0.150, 0.600).

**Slow excitation (chirp 0.1–1 Hz):** every lag from 1 to 3 ms fits to within 0.00025° of the others, below the
0.005° noise; across the profile the armature drifts from 0.0074 to 0.0086 and damping from 0.143 to 0.155. **The
delay, armature and damping trade against each other**, and nothing in the data decides between them.

## Lessons (shared with this project's own fits)
1. **Excite above the closed-loop bandwidth** to separate delay from inertia; slow motions cannot.
2. **A low error does not mean the parameters are right.** PACE pilot S (known true values) fitted to 0.29° with the
   delay at 1.04 steps instead of 3 and armature off by 0.037 kg m² (`pace_reproduction_plan.md` (robot_world, not published)).
3. **Keep an independent check** for what trajectories cannot separate: a torque sensor, a step test that shows dead
   time vs rise, or a bench test. Then fix what it determines and fit the rest ([`real2sim_report.md`](https://github.com/waxz/robot_world/blob/main/docs/real2sim_report.md), lessons 7 and 9).
4. **Identified values are effective.** PACE's armature absorbs SEA spring dynamics and filters; its delay absorbs
   sampling, communication and the speed filter (chapter 14). Use them in the same simulator, with the same step and
   conventions, as they were fitted in.

## Beyond least squares
- **CMA-ES** over thousands of parallel simulations (PACE: 4,096 per generation in Isaac).
- **Differentiable simulation**: Kovalev et al. (IROS 2025) fit MuJoCo's armature, frictionloss and damping through
  MJX gradients on short segments (4 steps), and report that the result depends strongly on the initial guess.
- **Information-based experiment design**: choose excitation that maximizes the Fisher information of the parameters
  you need (chapter 22).

## A real drive against its datasheet

*Code: [`code/ch19_real_drive.py`](code/ch19_real_drive.py). Data: PACE's single Tytan hip drive
(`pace.zip`: `pace_data/1_in_air/single_drive/trajectories.npy`, copied to `data/pace/single_drive/`): 25 s chirps
logged at 10 kHz with dq currents, duty cycles, bus voltage, motor angle and speed, coil temperature. Datasheet: PACE
Table 2 (gear 5.6, $`k_i`$ 0.59 N m/A, $`R`$ 1.04 Ω, 48 V, motor 25 N m and 94 rad/s); the motor itself is unnamed.*

1. **Conventions from the data.** 13 pole pairs (angle coherence 0.975; next best 0.54). Motor/joint angle ratio
   5.458, not 5.6. The logged joint torque is $`3.136\,i_q`$, i.e. **computed from current** (0.560 N m/A at the motor),
   not measured. Phase-voltage logs carry a common mode; duty cycle × bus voltage gives the motor voltages.
2. **Parameters from the voltage equations** (least squares on $`v_{dq}`$, with the angle log skewed by −300 µs and the
   voltage acting one sample later): phase $`R`$ = 0.533 Ω, $`L`$ = 0.387 mH, $`|\psi|`$ = 28.85 mWb, so
   $`k_t = 1.5p\psi`$ = **0.563 N m/A**. Datasheet $`k_i`$ 0.59 is 4.8 % higher; the drive's own scaling (0.560) agrees
   with the back-EMF. Datasheet $`R`$ 1.04 Ω is **line to line**: phase 0.52 Ω, +3 % for the 33 °C coil.
3. **Our dq model replayed** with the measured voltages and speed over the whole 25 s: $`i_q`$ RMSE 2.03 A (fitted
   values), 2.26 A (datasheet $`k_i`$ with $`R`$/2), 3.45 A (datasheet $`R`$ read as a phase value), against 6.79 A RMS
   of $`i_q`$. The remaining error includes the 13° angle noise, dead time and timing jitter of the logs.
4. **Envelope.** Physics allows $`V_{bus}/\sqrt3/(p\psi)`$ = **74.5 rad/s** at the motor (bus 48.4 V, sagging to
   40.7 V); the robot reached 71.4 rad/s, was voltage-saturated 5.5 % of the time, and only 0.4 % of samples above
   50 rad/s exceed the physics envelope. The datasheet's **94 rad/s is not reachable** without field weakening; the
   authors' simulation line through 27 N m and 94 rad/s lies a median 8.1 N m above the measured torque at speed.

![Tytan drive: measured operating points, the datasheet's torque-speed limits and the physics envelope](figures/tytan_measured_vs_datasheet.png)

*Figure: [`code/ch03_plots.py`](code/ch03_plots.py), all 15 single-drive recordings (every 20th sample). None of the
193,842 points lies outside the 48.4 V physics envelope; the datasheet line allows high-speed torque the drive cannot
produce, and bus sag (dotted, 40.7 V) shrinks the envelope further.*

**Lessons.** Read resistance as line to line unless stated; take $`k_t`$ from the back-EMF; derive the speed limit
from $`k_t`$, $`p`$ and the real bus voltage, not from the datasheet's speed line.
