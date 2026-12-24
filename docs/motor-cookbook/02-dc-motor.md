# 2. The DC motor model

*Level: beginner. Needs: chapter 1. Code: [`code/ch02_dc_motor.py`](code/ch02_dc_motor.py).*

## The model

Two equations, one electrical and one mechanical:

$$ L\frac{di}{dt} = v - R\,i - K\omega, \qquad J\frac{d\omega}{dt} = K\,i - b\,\omega - \tau_{load}. $$

Five numbers describe the motor: $`R`$, $`L`$, $`K`$, $`J`$ (rotor inertia), $`b`$ (viscous drag). This is also exactly what
gym-electric-motor's `DcPermanentlyExcitedMotor` integrates; chapter 18 checks that to 3e-7 A.

## Two time constants

- **Electrical** $`\tau_e = L/R`$: how fast current follows voltage.
- **Mechanical** $`\tau_m = J R / K^2`$: how fast speed follows voltage.

For the example motor ($`K`$ = 0.1, $`R`$ = 0.25 Ω, $`L`$ = 0.1 mH, $`J`$ = 1e-4): $`\tau_e`$ = 0.40 ms, $`\tau_m`$ = 2.50 ms.
Because $`\tau_e \ll \tau_m`$, the two poles are close to $`-1/\tau_e`$ and $`-1/\tau_m`$ (exact: 0.50 and 2.00 ms), and a
48 V step from rest reaches 63 % of its 480 rad/s no-load speed in 2.57 ms.

**The starting current.** On that step the current peaks at 151 A, close to the stall current $`V/R`$ = 192 A. Every real
drive therefore limits current. "Apply a voltage" is a poor model of a robot actuator; "command a current" is better.

## Steady state: the torque-speed line

Set the derivatives to zero: $`i = (v - K\omega)/R`$, so torque falls linearly with speed:

$$ \tau = \frac{K}{R}\,(v - K\omega). $$

Two points define the line: **stall torque** $`K v/R`$ (19.2 N m) and **no-load speed** $`v/K`$ (480 rad/s, a little
less with friction). Two classic results follow (the demo checks both):

- **Maximum power** is at half the no-load speed: $`P_{max} = (v - R i_0)^2/(4R)`$ = 2,292 W.
- **Maximum efficiency** is near no-load: $`\eta_{max} = (1-\sqrt{i_0/i_{stall}})^2`$ = 90.1 % at 95 % of no-load
  speed, with no-load current $`i_0`$ = 0.5 A.

So a motor run for power is not run for efficiency. Robot joints spend most of their time at low speed and high
torque: the least efficient corner. That is why the **motor constant** $`K_m = K/\sqrt R`$ (torque per square root of
copper loss, chapter 3) matters more for legs than peak efficiency.

## The line is a simplification

The straight line holds for a DC motor with small inductance in steady state. Brushless motors under FOC add the
inductive voltage drop $`\omega_e L i`$, which bends the line at high speed and current. Chapter 9 shows by how much, and
chapter 17 shows what this means for Isaac Lab's `DCMotor` model, which uses the straight line.

## Recipe
1. From a datasheet, get $`K`$, $`R`$ (chapter 3); from them, stall torque and no-load speed.
2. Compare $`\tau_e`$ with your control period: below it, current dynamics are invisible.
3. Use $`\tau = K/R\,(v-K\omega)`$, capped by the current limit, as the first actuator limit.
