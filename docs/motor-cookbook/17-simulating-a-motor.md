# 17. Simulating a motor: how much is enough

*Level: advanced. Needs: chapters 2, 5, 8, 9 and 14. Code: [`code/ch17_full_stack.py`](code/ch17_full_stack.py),
[`code/motorsim/`](code/motorsim/).*

## The full stack and its fidelity levels

```
L5  switching inverter (PWM edges, dead time)          -- electrical design only (chapter 4)
L4  FOC + dq motor + mechanics all at the PWM rate      -- reference ("tight coupling")
L3  FOC + dq motor at the PWM rate, mechanics at 1 kHz  -- motorsim.FOCDrive (co-simulation)
L2b PD + quasi-static FOC envelope (voltage ellipse)    -- motorsim.foc_envelope_clip
L2  PD + linear DC torque-speed clip                    -- Isaac Lab DCMotor
L1  PD + constant torque limit                          -- Isaac IdealPD with effort limit
L0  ideal PD torque
```

Chapter 4 showed that L5's mean current equals the averaged model within 1 %; here we score L0–L3 on the example QDD
joint (BLDC, 14 pole pairs, 48 V, 40 A, 9:1 gear, link 0.01 kg m², armature 0.0081 kg m²) against L3, so that only the
motor model differs. All run with semi-implicit Euler mechanics at 1 kHz, like MuJoCo.

## Results

**A chirp, 0.5–10 Hz, 0.8 rad, $`k_p`$ = 300, $`k_d`$ = 5.** Peak speed 39.3 rad/s; the voltage limit never binds.

| level | angle RMSE vs L3 | max error | torque RMSE | cost per simulated second |
|---|---|---|---|---|
| L0 ideal PD | 0.163° | 1.90° | 0.63 N m | 1.3 ms |
| L1 constant limit | 0.012° | 0.04° | 0.02 N m | 4.0 ms |
| L2 linear DC clip | 0.012° | 0.04° | 0.02 N m | 6.9 ms |
| L2b FOC envelope | 0.012° | 0.04° | 0.02 N m | 15.5 ms |
| L3 FOC drive | – | – | – | 361 ms |

**A fast 1.5 rad step, $`k_p`$ = 400, $`k_d`$ = 3.** Peak speed 44.4 rad/s (no-load 46.2); voltage-limited 3.7 % of the time.

| level | angle RMSE vs L3 | max error | torque RMSE |
|---|---|---|---|
| L0 ideal PD | 12.47° | 69.0° | 45.1 N m |
| L1 constant limit | 3.18° | 13.6° | 7.8 N m |
| L2 linear DC clip | 0.21° | 1.08° | 1.18 N m |
| L2b FOC envelope | 0.17° | 1.04° | 0.86 N m |

**Torque at a held speed** (36 N m requested):

| joint speed | FOC drive (d-axis priority) | FOC envelope | linear DC line |
|---|---|---|---|
| 0–30 rad/s | 36.00 | 36.00 | 36.00 |
| 36 rad/s | 26.26 | 26.23 | 32.36 |
| 40 rad/s | 16.64 | 16.64 | 19.66 |
| 44 rad/s | 6.41 | 6.41 | 6.95 |

With vector-scaling saturation instead, 40 rad/s gives 14.59 N m: the drive firmware sets the last part of the envelope.

**Coupling and integration.** Running the mechanics at 20 kHz instead of 1 kHz changes the motion by 0.23–0.34°, and
it changes the *ideal* model by the same amount (0.30–0.31°). That error is the 1 kHz integrator, not the motor, and
not the explicit coupling (motor speed frozen during a physics step). **Halving the physics step matters more than any
motor detail below L2.**

**The current loop.** The current reaches 90 % in 0.25 ms, well inside one 1 ms physics step; as a delay on a trajectory
it counts for 0.05 ms (chapter 14).

## Recommendation

1. **Always**: armature $`N^2J_r`$ in the rigid-body model (it is mechanics, not actuator), friction, the torque limit,
   and the real control timing (PD rate, communication delay). These dominate.
2. **When the task reaches top speed** (sprinting, jumping, fast swing, recovery): a voltage envelope. Use the
   quasi-static FOC envelope with $`v_d`$ kept (L2b): same cost class as Isaac's `DCMotor`, closer to the real drive
   (0.17° vs 0.21° here; 6 N m less error in torque near top speed on this motor, 67 N m on GEM's high-inductance
   motor, chapter 9).
3. **The full FOC drive (L3)** only to validate cheaper models, to study the drive itself (saturation strategy, field
   weakening, current-loop tuning), or when the physics step is shorter than ~5× the current-loop time constant. It is
   25–200× more expensive (on a GPU, 51–92 ms per 2.5 ms step for 4096×12 joints, chapter 18).
4. **Switching (L5)** never for robot motion.
5. **Thermal state** for long missions or thermal-aware policies; **SEA spring** explicitly for SEAs (chapter 11).

**Scope.** These numbers come from one illustrative QDD joint and one link. Before applying them to ANYmal (SEA) or a
humanoid, re-run [`ch17_full_stack.py`](code/ch17_full_stack.py) with that robot's motor and drive values: the inductive
term $`\omega_e L I / V_{max}`$ decides how far L2 and L2b drift apart.
