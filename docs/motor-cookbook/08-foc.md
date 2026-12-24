# 8. Field-oriented control: the current loop

*Level: intermediate +. Needs: chapters 5–7. Code: [`code/ch08_foc.py`](code/ch08_foc.py), [`code/motorsim/foc.py`](code/motorsim/foc.py).*

## The loop

Every PWM period ($`T_s`$ = 50 µs at 20 kHz):

1. sample the phase currents and the rotor angle;
2. Clarke and Park → $`i_d, i_q`$;
3. PI controllers: $`i_d^* = 0`$ (surface PM), $`i_q^* = \tau^*/K_t`$;
4. add decoupling feed-forward: $`v_d \mathrel{-}= \omega_e L_q i_q`$, $`v_q \mathrel{+}= \omega_e(L_d i_d + \psi)`$;
5. limit the voltage vector to $`V_{dc}/\sqrt3`$, with anti-windup;
6. inverse Park → SVPWM duties, applied in the **next** period.

Steps 1–6 are `FOCDrive.step` in motorsim.

## Tuning by pole-zero cancellation

Each axis is an RL circuit, $`1/(Ls + R)`$. Choose $`K_p = L\,\omega_c`$ and $`K_i = R\,\omega_c`$: the PI zero cancels the
plant pole, and the open loop is $`\omega_c/s`$, a first-order closed loop with bandwidth $`\omega_c`$. Neat, and it needs
only $`L`$ and $`R`$.

## The delay sets the limit

The computation delay (one period) plus PWM averaging (half a period) add about $`1.5\,T_s`$ of dead time. With it, the
phase margin is roughly $`90^\circ - \omega_c \cdot 1.5\,T_s`$. The demo, at 20 kHz:

| bandwidth | $`\omega_c T_s`$ | phase margin | overshoot | 90 % rise |
|---|---|---|---|---|
| 500 Hz | 0.16 | ~76° | 0.3 % | 0.60 ms |
| 1 kHz | 0.31 | ~63° | 2.9 % | 0.25 ms |
| 3 kHz | 0.94 | ~9° | 88.8 % | 0.15 ms |

**Rule of thumb:** current-loop bandwidth up to about $`f_{pwm}/20`$. A 20 kHz drive has about 1 kHz of current bandwidth,
so current settles in a quarter of a millisecond.

## Decoupling

At speed, the $`\omega_e L`$ cross terms make a step in $`i_q`$ disturb $`i_d`$. At 300 rad/s (ωe = 4,200 rad/s), a 20 A step
in $`i_q`$ pushes $`i_d`$ to 9.82 A without feed-forward and to 4.07 A with it, **2.4× better, not perfect**: the
feed-forward uses currents one period old. Field weakening and high-speed operation depend on good decoupling.

## Anti-windup and saturation strategy

When the voltage vector hits $`V_{dc}/\sqrt3`$, the integrators must stop growing (conditional integration in motorsim),
and the drive must decide how to shrink the vector:

- **d-axis priority**: keep $`v_d`$ (needed to hold $`i_d`$), give $`v_q`$ what is left;
- **scaling**: shrink both, keeping the direction.

They give **different torque at the voltage limit**: at 40 rad/s on the example joint, 16.64 N m with d-axis priority
(exactly the ideal envelope) and 14.59 N m with scaling (chapter 17). This "last 10 %" of the envelope depends on the
drive firmware, which is rarely documented. Measure it if your task runs there.

## Beyond PI
- **Deadbeat and model predictive control** (FCS-MPC chooses one of the inverter's eight switching states per period by
  predicting the next current): faster, but sensitive to parameters, with variable switching frequency.
  gym-electric-motor ships an MPC current-controller example.
- **Direct torque control (DTC)**: hysteresis on torque and flux, no PWM; used in industry, rare in robots.
- **Learned current control**: GEM was built for this (reinforcement learning on the drive); for robot joints, PI FOC
  is the norm and good enough.

## Testing an FOC algorithm on one motor

*Code: [`code/ch08_foc_bench.py`](code/ch08_foc_bench.py) (needs gym-electric-motor for part 1: `GEM_PYTHON`).*

To test the FOC algorithm itself (not a robot), simulate **one motor with its speed held**, as on a dynamometer, and
make the **simulation step equal to the control step**: one call per PWM period (50 µs). The controller is plain code
(`motorsim.FOCController`: sampled currents and angle in, duties out), so the same code runs on every plant and could be
replaced by firmware compiled as a library.

**1. Two plants agree.** The same controller on gym-electric-motor (averaged B6 bridge, `ConstantSpeedLoad`,
`DeadTimeProcessor(steps=1)`) and on motorsim (voltage held in dq): currents within 4e-5 A at standstill and 3.3e-4 A at
300 rad/s. Cost per 50 µs step: GEM about 190 µs, motorsim about 30 µs (4 s and 0.6 s per second of motor time).

**2. GEM's default has no computation delay.** An action acts in the same step it was computed from; a real drive
applies it one period later. Without `DeadTimeProcessor`, a 3 kHz current loop looks fine (0.8 % overshoot); with the
one-period delay it rings at 88.8 %. **Always add the dead-time wrapper**, or you tune a loop that does not exist.

**3. GEM and motorsim's default hold the voltage constant in dq over a step.** A real inverter holds the *phase*
voltages, so in dq the voltage turns back by $`\omega_e T_s`$ during the period (0.21 rad at 300 rad/s for 14 pole
pairs). Firmware compensates by advancing the inverse-Park angle by about 1.5 periods (1 for the computation delay, ½
for the average over the period). motorsim's `Drive(hold="abc", angle_comp=...)` models this; GEM cannot:

| at 300 rad/s, i_q step to 20 A | overshoot | peak \|i_d\| |
|---|---|---|
| dq hold (ideal, as GEM) | 0.0 % | 3.01 A |
| abc hold, advance 1.5 periods | 0.0 % | 3.05 A |
| abc hold, advance 1.0 period | 6.7 % | 4.39 A |
| abc hold, no advance | 16.2 % | 7.19 A |

Near the voltage limit it decides the torque (i_q* = 40 A, held speed):

| speed | $`\omega_e T_s`$ | dq hold | abc, 1.5 | abc, 1.0 | abc, none |
|---|---|---|---|---|---|
| 300 rad/s | 0.21 | 3.66 N m | 3.68 | 3.65 | 3.49 |
| 360 rad/s | 0.25 | 1.85 | 1.88 | 1.80 | −2.22 |
| 390 rad/s | 0.27 | 0.91 | 0.96 | −0.37 | −10.76 |

Without the advance, a motor asked for full forward torque near top speed **brakes**. On a dq-hold plant this bug is
invisible.

**Which plant for which question**

| question | plant | step |
|---|---|---|
| tuning, decoupling, saturation, anti-windup, field weakening, MTPA | GEM or motorsim (dq hold) + one-step delay | PWM period |
| angle compensation, delays, high pole counts or speeds ($`\omega_e T_s \gtrsim 0.05`$) | motorsim `hold="abc"` | PWM period |
| other machines (induction, SynRM, DC), MPC or RL current control | GEM (`gem_controllers` has PI and MPC references) | PWM period |
| current ripple, ADC sampling instant, dead-time distortion, PWM edges | switching model (chapter 4) or GEM's finite converters | ≤ 1/20 of the period |
| what the robot sees (joint torque, envelope, delay) | the result of the above, reduced to chapter 17's L2b + delay | physics step |
