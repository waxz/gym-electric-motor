# 1. What a motor is

*Level: beginner. Needs: nothing. Code: none.*

## Two laws do all the work

An electric motor turns electrical power into mechanical power with two effects that are really one:

1. **Force on a current in a magnetic field** (Lorentz): a wire of length $`\ell`$ carrying current $`i`$ across a field
   $`B`$ feels a force $`F = B\,i\,\ell`$. Put the wire on a rotor of radius $`r`$ and you get torque $`\tau = B\,i\,\ell\,r`$.
   Collect the geometry into one number and **torque is proportional to current**: $`\tau = K_t\, i`$.
2. **Voltage from a moving conductor** (Faraday): the same wire moving through the field generates a voltage, the
   **back-EMF**, $`e = K_e\,\omega`$. It opposes the supply, so a spinning motor draws less current.

In SI units $`K_t = K_e`$ (chapter 3 shows why: power in equals power out). This single constant links the electrical
side (volts, amps) and the mechanical side (newton-metres, rad/s). Everything else in this book refines this picture.

## The energy view

Electrical power in is $`v\,i`$. Part is lost as heat in the winding, $`i^2R`$; the rest, $`e\,i = K\omega i = \tau\omega`$,
becomes mechanical power. So:

- **Torque costs current, and current costs heat** ($`i^2R`$), even when nothing moves. A robot standing still heats its
  knee motors. This is the main limit of legged robots (chapter 12).
- **Speed costs voltage.** The back-EMF grows with speed; when it reaches the supply voltage, the motor cannot push
  current in, and torque falls to zero. This is the speed limit (chapters 2 and 9).

## The motor families in robots

| family | how commutation happens | where you meet it |
|---|---|---|
| brushed DC | mechanical brushes switch the windings | toys, small grippers, older arms |
| brushless DC / PMSM | electronics switch three phases using a rotor angle sensor | nearly every modern robot joint, drones |
| stepper | many poles, open-loop steps | 3D printers, cheap positioners |
| induction | rotor currents induced by a rotating field | cars, industry; rare in joints |

**BLDC and PMSM** are the same machine with different back-EMF shapes (trapezoidal vs sinusoidal) and drive styles
(six-step vs field-oriented control). In robotics "BLDC" usually means a permanent-magnet motor driven by FOC.

## The chain from command to joint

```
command (position, torque)      high-level control (chapter 14)
   -> current reference           torque = Kt * current
   -> current controller (FOC)    chapter 8
   -> voltage via PWM inverter    chapters 4 and 6
   -> motor windings              chapters 2 and 5
   -> rotor torque -> gearbox     chapter 10
   -> joint torque -> robot
```

Each arrow has a limit (current, voltage, heat, gear strength) and a delay (sampling, filtering, communication).
Simulating a motor (chapter 17) means deciding which of those limits and delays matter for your task.

## Check yourself
- Why does a motor held at stall get hot while doing no mechanical work?
- Why does a motor without load reach a top speed and not accelerate forever?
