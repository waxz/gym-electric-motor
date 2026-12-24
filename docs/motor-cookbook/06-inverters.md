# 6. Inverters and space-vector PWM

*Level: intermediate. Needs: chapters 4 and 5. Code: [`code/ch06_svpwm.py`](code/ch06_svpwm.py).*

## Three half-bridges

A three-phase inverter has three legs, each a half-bridge like chapter 4's. Each leg's average output is
$`d_k V_{dc}`$ with duty $`d_k \in [0,1]`$. The motor neutral floats, so only differences between legs reach the windings:
adding the same offset to all three duties changes nothing the motor sees (the demo checks that $`v_a - v_b`$ is
unchanged).

## How much voltage you really get

- **Sine PWM** ($`d_k = 0.5 + v_k/V_{dc}`$): the linear range ends at a phase amplitude of $`V_{dc}/2`$ (demo: 24.00 V on 48 V).
- **Space-vector PWM**, which is the same as adding the "min–max" offset $`-\tfrac12(\max v + \min v)`$ to all three
  references: the linear range reaches $`V_{dc}/\sqrt3`$ (27.71 V), **15.5 % more**.

So the dq voltage available to FOC is a **circle of radius $`V_{dc}/\sqrt3`$**. This is $`V_{max}`$ in chapters 8, 9 and
17. Beyond it ("overmodulation") the drive can squeeze out a little more with distortion, up to six-step operation at
$`2V_{dc}/\pi`$ fundamental amplitude.

The demo also builds one centre-aligned PWM period from the duties and checks that the average phase voltage equals the
reference within 0.01 V. This is the basis of the averaged model used everywhere in this book.

## For simulation
- Use the dq voltage limit $`\lVert v_{dq}\rVert \le V_{dc}/\sqrt3`$ (a common mistake: $`V_{dc}/2`$, or $`V_{dc}`$).
- Include the bus voltage you really have: a 48 V nominal battery may be 42 V when low.
- Dead time and device drops subtract roughly another volt or two (chapter 4).
