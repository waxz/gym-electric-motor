# 4. Power electronics: H-bridges and PWM

*Level: beginner +. Needs: chapter 2. Code: [`code/ch04_pwm.py`](code/ch04_pwm.py).*

## Switching instead of resisting

A drive does not produce a variable voltage directly. It switches transistors fully on or off at a fixed frequency
(typically 10–40 kHz in robot drives) and varies the fraction of time they are on, the **duty cycle** $`D`$. The winding
inductance smooths the current. A half-bridge gives an average of $`D\,V_{dc}`$; an H-bridge, between $`-V_{dc}`$ and $`+V_{dc}`$.

## The averaged model is exact on average

The demo switches a half-bridge at 20 kHz into the example DC motor at a held speed (back-EMF 10 V) with $`D`$ = 0.5:

- switching simulation: mean current 56.48 A; averaged model $`(DV - e)/R`$: 56.00 A (within 1 %);
- **current ripple** 6.00 A peak-to-peak, exactly the formula $`\Delta i = V_{dc} D(1-D)/(L f_{sw})`$, largest at $`D`$ = 0.5.

So for anything slower than the PWM period, **simulate the average voltage**. The ripple matters for losses, acoustic
noise and current sensing (sample at the middle of the period, where the ripple crosses its mean), not for joint motion.

## Dead time

The two transistors of a leg must never be on together (shoot-through), so the drive inserts a short **dead time**
$`t_d`$ where both are off. The current then flows through a diode, chosen by the current's sign. Effect: a voltage error
$`\Delta V = V_{dc}\,t_d\,f_{sw}\,\mathrm{sign}(i)`$. With 1 µs at 20 kHz: 0.96 V, 2 % of the bus; the demo's mean
current drops from 56.48 to 52.64 A, exactly as predicted.

Dead time looks like **Coulomb friction in voltage**: a sign-dependent error that distorts small currents and produces
torque ripple at low speed. Drives compensate it; a simulator can usually ignore it after compensation.

## What to keep for simulation
- Averaged voltage, limited to the bus.
- The bus voltage itself may sag under load (battery resistance) or rise when braking (regeneration): both change the
  speed limit (chapter 9).
- Switching detail only for electrical design questions (losses, EMI, current sensing).
