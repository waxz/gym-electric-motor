# Progress (2026-12-25)

What the motor work has produced so far, what it showed, and what is open. Details are in the chapters named;
every number is printed by a script in `code/` (`python code/run_all.py`: 29/29 demos pass, with `GEM_PYTHON` and
`ISAAC_PYTHON` set).

## What exists

| part | where | state |
|---|---|---|
| cookbook, 23 chapters, beginner to PhD | this folder | all chapters with self-checking demos; Mirror tables in [MIRROR.md](MIRROR.md) |
| motorsim: FOC drive, dq PMSM, abc/dq voltage hold, sensor delays, gear; numpy or torch | `code/motorsim/` | adapters for MuJoCo, Isaac Lab (headless API tested), gym-electric-motor |
| this repository (gym-electric-motor fork), `master` | [github.com/waxz/gym-electric-motor](https://github.com/waxz/gym-electric-motor) | 2 bug fixes, dependency cleanup, CI fixed, FOC test-bench example, C++ core with sensor delays; CI green on 42d1329 |
| C++ core (header-only) for testing C++ FOC code | `cpp/` | matches GEM to 1e-9 (golden trajectories regenerated in CI); 68–82 ns per control period |
| joint control stack (C++): MIT mode, cascade position, impedance, compliance, force | `cpp/include/gem/joint_control.hpp`; chapter 24 | checked against theory; figures in chapter 24 |
| measured baselines | `data/pace/single_drive/` (Tytan), `data/u8_kv100_dyno/` (processed + 192 raw logs, 1.1 GB) | used in chapters 19 and 23 |

## Key results

| question | answer | chapter |
|---|---|---|
| how much of a motor must a robot simulator model? | torque limit always; voltage envelope near top speed; the current loop almost never (it settles in 0.25 ms) | 17 |
| is the simulator's numerics right? | equals GEM to 1e-9 (C++ and Python) | 18 |
| do datasheets agree with themselves? | maxon exactly; robot-actuator sheets compute no-load speed as Kv·V/N and mix $`K_t`$ conventions | 3 |
| does a datasheet-only simulator predict a real motor? | **no**: U8 map RMSE 118 % of RMS torque | 23 |
| with identified parameters? | Tytan current loop within 1 dB / 6°; Tytan envelope 0 % violations; U8 ≤ 10 A within 13 % on held-out voltage | 19, 23 |
| why does the U8 lose torque at speed? | the drive's current vector lags the q axis by a measured 0.39 ms (53° and 40 % of the torque at 1,000 rpm), plus about 0.12 N m losses; the lag is on the angle path | 23 |
| which delays does a drive have? | computation/PWM (no steady-state effect), angle (lag), current sampling (lead, and loop delay), loop dynamics, command; only angle minus current delay is visible in steady state | 23 |
| does the joint control stack behave as theory says? | yes: MIT renders kp (20.0/40.0/80.0), impedance yields 2/K, compliance 2/Ka, force holds 5.000 N m on 500–10,000 N m/rad walls with enough damping; sensorless force is biased by gravity | 24 |
| do robot-actuator datasheets agree with themselves? (15 sheets, C++ checker) | 19 of 57 checks off by > 15 %: RobStride Kt × I_peak 16–33 % above the peak torque (saturation), a ×1000 unit error on RobStride 00–02, CubeMars AK60-6 contradicts itself; RobStride 06 consistent, and GEM built from it alone reproduces no-load speed and rated torque within 4 % | 3 |
| does the C++ core agree with a real motor? | U8 dyno map, held-out 36 V: 13 % RMSE (≤ 10 A) and 18 % (all currents) with the measured 0.39 ms angle lag; 55–68 % without it | 23 |
| can GEM's parameters be identified automatically? (`gem/identify.hpp`) | from the U8 24 V map alone: held-out 36 V RMSE 11 % (≤ 10 A) and 14 % (all currents) in the full simulation, better than the hand-built chapter 23 model (13 %, 20 %); flux within 2 % of the phase-log value; datasheets reconciled (RobStride 06 27 % → 3 %) | 19, 23 |
| GEM bugs found | shared initializer state between loads; finite converters interlocked for the whole step | 18, 21 |

## Open

1. **U8 above 10 A:** angles not robust (R·I comparable to the back-EMF); needs R at coil temperature.
2. **Tytan angle lag depends on load** (514 → 119 µs); four hypotheses ruled out; needs drive-internal synchronous logs.
3. **Absolute delays on Tytan** (encoder vs true angle) are not identifiable from the external logs.
4. **Isaac Lab:** motorsim actuators tested through the actuator API only, not in a full scene; the full FOC drive is
   too slow for RL on the GPU (51–92 ms per step) until it is a fused kernel.
5. **ANYmal:** all motor results are for the example joint, Tytan and the U8; ANYmal's SEA drives are untested here.

## Next

1. U8: estimate R(T) from the logs, extend the angle measurement to 30–50 A, and check the delay over the whole map.
2. Fit the Tytan current loop into the C++ `FocPi` and publish it as a validated example in `cpp/examples/`.
3. Add flux-map saturation and an inverter voltage-error model to the C++ core (motulator shows the interfaces).
4. On a motor we control: log angle, currents and duties inside the drive at the PWM rate, and identify every delay.

## Lessons

Recorded as case studies 1–29 in [chapter 21](21-case-studies.md). The short version:
- datasheets are starting points for identification, not models (16, 17, 22);
- fit on one condition, test on another; a parameter that moves with the fitting range is absorbing something (23);
- run sensitivity tests before trusting derived quantities, and report the robust range (24);
- use transient consequences to attribute what steady state cannot (25); stop when unknowns trade one for one (28);
- separate model error from log error (29); record ruled-out hypotheses instead of forcing a model (26);
- in foreign code: find the contract before fixing (18), edit byte-exactly (19), put large data on disk (20).
