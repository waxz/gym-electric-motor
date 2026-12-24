# 15. Sizing a motor and gear for a joint

*Level: advanced. Needs: chapters 2, 3, 10 and 12. Code: [`code/ch15_sizing.py`](code/ch15_sizing.py).*

## The method

1. Get the joint's torque and speed over a representative task: from a simulation, motion capture, or a recorded
   robot. Include stance, not only swing.
2. For each candidate motor and gear ratio $`N`$, map to the motor: $`\tau_m = \tau_L/N + N J_r\ddot q`$ (the motor also
   accelerates its own rotor), $`\omega_m = N\dot q`$, $`i = \tau_m/K_t`$.
3. Check three limits:
   - **peak current** ≤ the drive's limit;
   - **RMS current** ≤ the continuous current (thermal, chapter 12; use $`R`$ at hot temperature);
   - **voltage** $`\max|R i + K\omega_m| \le V`$ (or the FOC envelope, chapter 9).
4. Among feasible designs, minimize copper loss, mass, or reflected inertia, depending on what matters.

## Example

A knee-like task: a 2 Hz swing of 0.6 rad on 0.05 kg m², gravity, and a 15 N m stance load for half the cycle (peak
18.1 N m, RMS 10.8 N m, 7.5 rad/s). The example motor, 48 V, 40 A peak, 11.77 A continuous:

| N | RMS current | peak current | voltage | copper loss | |
|---|---|---|---|---|---|
| 4 | 27.1 A | 45.6 A | 13.0 V | 184 W | too much current |
| 8 | 13.7 A | 23.4 A | 10.8 V | 47 W | too hot |
| 10 | 11.0 A | 19.0 A | 11.4 V | 30 W | feasible (lowest) |
| **40** | 4.2 A | 8.3 A | 31.1 V | **4.3 W** | least heat |
| 62 | 4.8 A | 8.8 A | 47.4 V | 5.8 W | feasible (highest) |
| 150 | 10.2 A | 15.4 A | 113 V | 26 W | needs too much voltage |

Too low a ratio fails on current and heat; too high fails on voltage, and rotor acceleration ($`N J_r \ddot q`$) eats the
gain. The heat optimum ($`N`$ = 40) lies inside the feasible range (10–62).

## What the optimum does not see

This task is slow and stance-heavy, so heat dominates and the optimum ratio is high. A legged robot also needs:
- **impact tolerance and back-drivability** (chapter 13): pushes $`N`$ down;
- **top speed** for running and recovery: pushes $`N`$ down;
- **reflected inertia** in the leg's swing dynamics.

QDD robots choose $`N`$ ≈ 6–10 knowingly, accepting more heat for transparency. Write those preferences into the cost
function instead of picking a ratio by habit.
