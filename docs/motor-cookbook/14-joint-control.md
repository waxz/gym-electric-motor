# 14. Joint control: position, impedance, force

*Level: intermediate +. Needs: chapters 8 and 13. Code: [`code/ch14_joint_control.py`](code/ch14_joint_control.py),
[`code/motorsim/control.py`](code/motorsim/control.py).*

## The cascade

```
policy / planner (50-400 Hz)  ->  joint controller (1-10 kHz, in the drive)  ->  FOC current loop (10-40 kHz)
   q*, qd*, tau_ff, kp, kd          tau* = kp (q* - q) + kd (qd* - qd) + tau_ff       i_q* = tau* / (N Kt)
```

Three modes, all the same law with different gains:

- **Position control** of a QDD robot is really **impedance control**: a virtual spring $`k_p`$ and damper $`k_d`$ around
  $`q^*`$. Legged-robot policies (PACE, Isaac Lab) send $`q^*`$ and fixed gains.
- **Torque (force) control**: $`k_p = k_d = 0`$, $`\tau^* = \tau_{ff}`$. On a QDD robot without torque sensors, torque comes
  from current ("proprioceptive" actuation).
- **Industrial position control**: cascaded position P → speed PI → current PI, with high gains: stiff, and not what a
  legged robot wants at the ground.

With a torque sensor (SEA, cobot), an outer torque loop closes on the measured torque instead of trusting current
(chapter 11).

## (a) A position-controlled drive looks like ideal PD plus a delay

The demo runs the example joint with the PD in the drive at 1 kHz and FOC at 20 kHz, then finds the pure delay that
makes an *ideal* PD reproduce the motion (resolution 0.05 ms):

| what is included | equivalent delay | fit error |
|---|---|---|
| FOC + PD sampled at 1 kHz | 0.55 ms | 0.002° |
| FOC only (PD at 20 kHz) | 0.05 ms | 0.001° |
| PD sampled at 1 kHz only (ideal torque) | 0.40 ms | 0.002° |

The delays add up, and the fit is nearly perfect. **This is why PACE's "ideal PD + delay" actuator works**, and what
its delay contains: mostly sampling and communication, hardly the current loop. (The current loop's 90 % rise time is
0.25 ms, but as a delay on a trajectory it counts for only 0.05 ms.) On real robots, add the bus latency between policy
computer and drive (milliseconds), which dominates.

## (b) Torque control without a torque sensor

Commanded current gives the motor torque; the gear's friction is subtracted before the joint. With 0.4 N m Coulomb and
some viscous friction, a 5 N m sinusoidal torque command while the joint is moved: **0.478 N m RMS error**. Friction
feed-forward removes most of it if the model is right (0.018 N m), and much less if Coulomb friction is estimated 30 %
low (0.122 N m). Sensorless force control is as good as your friction model.

## (c) Impedance with friction has a dead band

Friction $`f_c`$ holds the joint anywhere within $`\pm f_c/k_p`$ of the target: ±1.15° at $`k_p`$ = 20 N m/rad, ±0.23° at 100.
Low-gain policies on robots with gear friction see this as a steady position error, and a simulator without friction
does not.

## Disturbance observers (DOB)

A DOB estimates the unknown torque (friction, load) as the difference between the commanded torque and
$`J\ddot q`$ from the encoder, low-pass filtered, and feeds it back. It improves stiffness and force accuracy without a
torque sensor; its bandwidth is limited by speed-estimate noise (chapter 7). Not demonstrated here.

## For simulation
- Run the PD at its real rate with zero-order hold, or model the equivalent delay.
- Put the gains where the robot has them (in the drive, at kHz), not at the policy rate.
- Simulate friction in the joint if the robot uses low gains or sensorless force control.

## Mirror

| idea | project code | result |
|---|---|---|
| ideal PD + delay | PACE in `pace_repro/`; `IdealPD` in `real2sim/actuator.py` | PACE fit: delays of 1–4 physics steps across fits (not reliable; chapter 21) |
| delay split (dead time vs filter) | `real2sim/ident.py`, `torque_free.py` | split unresolved; it changes touchdown timing (chapter 21) |
