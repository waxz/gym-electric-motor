# 13. Actuators in robotics: types, working conditions, limits, trends

*Level: all. Needs: chapters 2, 10 and 11. Code: [`code/ch13_actuator_types.py`](code/ch13_actuator_types.py).*

This chapter is a survey with a few measurements. **What is measured** is marked with the demo; the rest is general
knowledge of the field, given as orientation and not checked here.

## 1. Where electric motors are used in robots

| robot | typical joint actuator | why |
|---|---|---|
| quadrupeds (Mini Cheetah style, Unitree-type) | **QDD**: large-diameter outrunner + 6–10:1 planetary, FOC drive in the joint | back-drivable, survives impacts, current = torque |
| ANYmal (this project's robot) | **SEA**: motor + high-ratio gear + torsion spring (ANYdrive) | torque sensing through the spring, impact protection |
| humanoids | harmonic or cycloidal rotary joints; increasingly **linear actuators** (roller or ball screws) in legs; QDD in some designs | high torque at the knee and hip, compact |
| industrial and collaborative arms | servo motor + **harmonic drive**, joint torque sensors on cobots | precision, no backlash; torque sensors give back the transparency the gear removes |
| hands and grippers | small brushed or BLDC motors with high-ratio gears, tendons | size; force from current or tactile sensing |
| drones | direct-drive outrunners, sensorless FOC or six-step | speed, mass; no zero-speed operation |
| wheeled bases | hub motors (direct drive) or geared BLDC | efficiency at speed |

## 2. The four joint architectures seen from the joint

The demo builds four joints with illustrative values for about the same task and reports what the robot "feels":

| type | armature $`N^2J_r`$ | back-drive friction | $`(NK_m)^2`$, torque² per copper watt | armature / 0.18 kg m² leg |
|---|---|---|---|---|
| direct drive | 0.0020 | 0.05 N m | 1.4 | 0.01 |
| QDD 9:1 | 0.0081 | 0.40 N m | 3.2 | 0.04 |
| harmonic 100:1 | 0.1000 | 3.00 N m | 25.0 | 0.56 |
| SEA 50:1 + spring | 0.0300 | 2.00 N m (behind the spring) | 9.0 | 0.17 |

The gear ratio trades **armature and friction** (grow with $`N^2`$ and $`N`$) against **torque per watt** (grows with
$`N^2`$). High ratios hold torque cheaply (good for a standing humanoid), low ratios are transparent (good for running).

**Impacts.** A 2 kg segment landing at 1 m/s: peak ground force 318 N (direct drive), 323 N (QDD), 322 N (SEA), 394 N
(harmonic). The ratio harmonic/direct drive is 1.240, exactly $`\sqrt{J_{eff}}`$ ratio (1.240): a rigid gear adds its
armature to the impacting mass, and the spring of the SEA hides it. With lighter legs or a stiffer ground, the
difference grows (the force scales with $`\sqrt{J_{eff}\,k_{ground}}`$).

## 3. Working conditions in legged robots

- **Mostly low speed and high torque**: stance holds body weight with the joints nearly still. This is the least
  efficient operating point (chapter 2) and the main source of heat (chapter 12).
- **Short bursts near the envelope**: swing, jumps, recovery steps and sprints reach top speed and peak torque within
  tens of milliseconds. The voltage limit (chapter 9) decides top speed.
- **Impacts** at every touchdown: shock loads on gear teeth, spikes in current and speed, encoder slip.
- **Frequent reversals**: friction and backlash act at every zero crossing (chapters 10 and 11).
- **Regeneration**: braking legs return energy to the bus; without a battery able to absorb it or a brake resistor,
  the bus voltage rises and drives trip.
- **Battery voltage sag**: the bus falls as the battery empties and under high current, lowering top speed.
- **Environment**: dust, water (IP rating), cold (grease, battery) and heat (derating).

## 4. Limits, and where each comes from

| limit | physics | what it bounds | where in this book |
|---|---|---|---|
| peak current | drive transistors, magnet demagnetization, magnetic saturation | peak torque | 3, 9 |
| voltage | bus voltage vs back-EMF + $`RI`$ + $`\omega_e L I`$ | top speed, torque at speed | 6, 9 |
| heat | $`I^2R`$ vs cooling | continuous torque, duration of peaks | 12 |
| gear | tooth strength, ratcheting of harmonic drives, backlash, wear | peak and impact torque, precision | 10 |
| bandwidth | current loop (~1 kHz), communication, sampling, filters | how fast torque follows a command | 8, 14 |
| sensing | encoder resolution, speed estimation, no torque sensor | damping quality, force accuracy | 7, 14 |
| friction | gears, seals, bearings | force control accuracy at low speed | 11, 14 |

## 5. Trends (orientation, not measured here)

- **Torque density**: larger-diameter, shorter motors (chapter 16 shows why $`K_m`$ favours radius), better cooling,
  higher pole counts.
- **Integrated actuators**: motor, gear, FOC drive, encoders and network (EtherCAT, CAN-FD) in one housing; the joint
  becomes a torque-controlled network device.
- **Higher bus voltages** (48 V and above for humanoids) for top speed without huge currents; GaN transistors for higher
  PWM frequency and smaller drives.
- **Dual encoders** (motor and joint side) to see backlash and compliance.
- **Gears for legs**: QDD for quadrupeds; cycloidal and planetary roller-screw linear actuators for humanoid legs;
  harmonic drives remain in arms.
- **Actuator-aware learning**: identified actuator models (PACE), actuator networks, thermal-aware policies; energy
  rewards based on motor physics.
- **Simulator support**: MuJoCo's `dcmotor` actuator (current, voltage, thermal, cogging, LuGre), Isaac Lab's DC-motor
  and learned actuators.

## 6. How to simulate each architecture

| architecture | minimum model | add when |
|---|---|---|
| direct drive / QDD | rigid joint + armature $`N^2J_r`$ + Coulomb and viscous friction + torque limit | top speed matters → voltage envelope (ch. 17); sensorless force control → friction model (ch. 14) |
| harmonic drive | as above, with larger friction (load- and speed-dependent) and joint stiffness | precision or vibration matters → flexspline compliance, torque ripple at 2× input frequency |
| SEA | motor side + spring + inner torque loop as states ([`real2sim/sea.py`](https://github.com/waxz/robot_world/blob/main/real2sim/sea.py)) | always: the spring mode is in the controller's band (chapter 11) |
| linear screw actuator | rotary motor + lead $`\ell`$: force = $`2\pi\eta\tau/\ell`$, reflected mass $`J_r(2\pi/\ell)^2`$, plus the leg linkage | the linkage makes the effective ratio vary with joint angle |
