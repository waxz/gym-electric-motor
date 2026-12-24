# 7. Sensors: encoders, current, estimation

*Level: intermediate. Needs: chapter 5. Code: [`code/ch07_sensing.py`](code/ch07_sensing.py).*

## What a joint drive measures

| sensor | used for | typical |
|---|---|---|
| rotor angle (magnetic or optical encoder, motor side) | commutation (Park transform), speed, position | 12–17 bit |
| output angle (second encoder after the gear) | joint position without backlash and gear error | 14–20 bit |
| phase currents (shunts or Hall sensors) | the current loop | 12-bit ADC, sampled mid-PWM |
| bus voltage | voltage limit, feed-forward | |
| temperature (winding NTC, board) | derating | slow, often far from the hot spot |
| torque (strain gauges, spring deflection in an SEA) | torque control | only some robots |

## Speed from position: differences are noisy

Quantization error is uniform over one count $`\Delta`$, so a finite difference over $`T_s`$ has noise
$`\sigma = \Delta/(T_s\sqrt6)`$. A 14-bit encoder at 10 kHz: 0.383 mrad per count, **1.57 rad/s** of noise (measured
1.58). That is a lot for a damping term.

A **tracking observer** (a type-2 phase-locked loop) estimates angle and speed together: at 200 Hz bandwidth the noise
falls to 0.017 rad/s with no steady error at constant speed. The price is lag at frequencies near its bandwidth.
Drives use observers like this, or a low-pass filter on the difference. **This is a delay that a simulator must include
if the robot's damping uses the drive's speed estimate.** ANYdrive logs a speed about 3 ms late
(an ANYdrive SEA fit, `Tv` in [`data/anydrive/`](data/anydrive/sea_params_anydrive_grandtour.json)).

## Which side of the gear

A motor-side encoder seen at the joint is $`N`$ times finer (0.043 mrad at 9:1), but it measures the motor. Backlash,
gear compliance and a slipping belt are invisible to it (chapters 10 and 11). Many legged robots fuse both sides, or
calibrate the offset between them at start-up. A wrong offset is a constant **position bias**, which PACE identifies
per joint (chapter 19).

## Sensorless control

Without a rotor sensor, the drive estimates the angle from the back-EMF (observers, PLLs) or, at standstill, from
saliency with injected high-frequency signals. Back-EMF vanishes at zero speed, which is exactly where robot joints
spend their time. So robot joints use encoders; sensorless FOC is for fans, pumps and drones.

## For simulation
- Add encoder quantization and the drive's speed filter when you simulate the **controller's** inputs.
- Do not differentiate simulated positions and call it a sensor: use the simulator's speed plus the measured filter.
