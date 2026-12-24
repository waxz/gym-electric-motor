# 12. Heat: continuous and peak torque

*Level: intermediate. Needs: chapters 2 and 3. Code: [`code/ch12_thermal.py`](code/ch12_thermal.py).*

## One thermal node

Copper loss heats the winding; it cools to ambient through a thermal resistance:

$$ C\,\frac{dT}{dt} = i^2 R(T) - \frac{T - T_a}{R_{th}}, \qquad R(T) = R_0\,(1 + \alpha\,(T - T_0)),\ \alpha \approx 0.0039/\mathrm{K}. $$

Example: $`R_{th}`$ = 2 K/W, $`C`$ = 60 J/K (time constant 120 s), $`T_{max}`$ = 120 °C, ambient 25 °C.

## Continuous current, done right

Steady state at $`T_{max}`$: $`I_c = \sqrt{\Delta T / (R_{th}\,R(T_{max}))}`$ = **11.77 A**. Taking $`R`$ at 25 °C gives
13.78 A, **17 % too optimistic**. The demo checks that 1 % above $`I_c`$ does reach $`T_{max}`$.

Two more effects run in the same direction as the temperature rises: magnets weaken (lower $`K_t`$, so more current for
the same torque), and $`R`$ grows. Hot motors are weak motors.

## Peak duration

From 25 °C with one node:

| current | time to 120 °C | constant-R formula $`-\tau\ln(1-\Delta T/(I^2RR_{th}))`$ |
|---|---|---|
| 20 A | 60.2 s | 77.3 s |
| 30 A | 23.6 s | 28.5 s |
| 40 A | 12.8 s | 15.2 s |

## One node is optimistic for peaks

The winding is a small heat capacity attached to a large housing. A two-node model (winding 5 J/K, 0.5 K/W to the
housing; housing 55 J/K, 1.5 K/W to air) reaches 120 °C at 40 A after **1.3 s**, against 12.8 s for one node. For
peaks, the winding's own capacity decides, and a single-node model overestimates peak duration about tenfold. Drives
estimate winding temperature from such models because the sensor sits on the housing or board.

## For robots and simulators
- Standing robots heat their knees with no motion. Energy rewards in RL (PACE's motor-physics energy term) reduce this.
- Simulators rarely model heat. MuJoCo's dcmotor has a thermal state; Disney's Olaf work adds a thermal actuator model
  and gives temperatures to the policy (arXiv:2512.16705, seen in search, not read). For long missions, a thermal model
  and derating belong in the simulator; for a 20 s RL episode they usually do not.
- The thermal model is not yet checked against measured temperatures (the Tytan and U8 datasets include coil
  temperatures).
