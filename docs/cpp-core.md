# gym-electric-motor core in C++

*Source: [`cpp/`](https://github.com/waxz/gym-electric-motor/tree/master/cpp). Tests: [`cpp/tests/`](https://github.com/waxz/gym-electric-motor/tree/master/cpp/tests), examples: [`cpp/examples/`](https://github.com/waxz/gym-electric-motor/tree/master/cpp/examples).*

A header-only C++17 port of gym-electric-motor's synchronous-motor simulation, made for testing **C++ current
controllers (FOC firmware code)** at the control rate: one `simulate()` call is one control period, as `env.step()`.

| header | contents | GEM counterpart |
|---|---|---|
| `gem/transforms.hpp` | Clarke, Park (amplitude-invariant), angle wrapping | `ThreePhaseMotor.t_23/t_32/q/q_inv` |
| `gem/motor.hpp` | PMSM in dq; SynRM as `psi_p = 0` | `PermanentMagnetSynchronousMotor`, `SynchronousReluctanceMotor` |
| `gem/converter.hpp` | `ContB6Bridge` (averaged, interlocking time), `FiniteB6Bridge` (8 switching states, interlocking) | `ContB6BridgeConverter`, `FiniteB6BridgeConverter` |
| `gem/load.hpp` | constant speed, polynomial static, external speed profile; a robot joint (gear, link, gravity, friction, wall, external torque) | `ConstantSpeedLoad`, `PolynomialStaticLoad`, `ExternalSpeedLoad` |
| `gem/system.hpp` | `SynchronousMotorSystem<Converter>`: ideal supply, step semantics, `DeadTimeProcessor` | `SynchronousMotorSystem`, `IdealVoltageSupply`, `DeadTimeProcessor` |
| `gem/controller.hpp` | `CurrentController`, `Measurement`, `Duty`: the firmware-facing interface | – |
| `gem/sensors.hpp` | encoder resolution and delay, current-sampling delay, offset, noise, quantization | – |
| `gem/foc_pi.hpp` | a reference FOC (the algorithm of `examples/foc_test_bench`) | – |
| `gem/bench.hpp` | runs a controller against the plant through the sensors, records a trace | – |
| `gem/datasheet.hpp` | 15 robot-actuator datasheets as published (RobStride 00–06, CubeMars, MyActuator, T-motor, maxon, Unitree), conversion to motor parameters, consistency checks | – |
| `gem/datasheet_sim.hpp` | a sheet's no-load speed, rated torque and held-speed torque simulated with the FOC drive | – |
| `gem/identify.hpp` | parameter identification: datasheet reconciliation; R, L, flux, inertia/friction, and drive lag + saturation + losses from a torque map | – |
| `gem/joint_control.hpp` | joint controllers (MIT mode, cascade position, impedance, compliance/admittance, force), joint sensing, `JointBench` (multi-rate) | – |

**Beyond GEM.** `VoltageHold::Abc` holds the phase voltages over a period, as a real inverter does, so that the angle
advance a firmware needs at high electrical speed (about 1.5 periods) can be tested; `VoltageHold::GemDq` (default)
reproduces GEM exactly. The plant also integrates the mechanical angle for encoder models.

## Test your own FOC

```cpp
#include "gem/bench.hpp"
struct MyFoc : gem::CurrentController {
  gem::Duty update(const gem::Measurement& m, const gem::CurrentReference& ref) override { /* your code */ }
};
gem::SystemConfig cfg;  cfg.tau = 50e-6;  cfg.u_sup = 48;  cfg.dead_time_steps = 1;  cfg.hold = gem::VoltageHold::Abc;
gem::ContPMSMSystem plant({14, 0.17, 6e-5, 6e-5, 0.1 / 21, 1e-4}, gem::ContB6Bridge(cfg.tau), gem::Load::constant_speed(300), cfg);
gem::Bench bench(plant, gem::SensorModel{/*encoder_bits=*/14});
MyFoc foc;
auto trace = bench.run(foc, [](double t) { return gem::CurrentReference{0, t > 0.01 ? 20.0 : 0.0}; }, 400);
```

Duties are in [-1, 1] per leg (leg voltage = duty · u_dc / 2, GEM's convention). The controller receives the sample
of period k and its output acts in period k + 1 with `dead_time_steps = 1`. A C function can be wrapped in a
`CurrentController` the same way. See `examples/foc_bench.cpp` and `tests/test_foc.cpp`.

## Joint control: position, MIT mode, impedance, compliance, force

```
outer (1 kHz):  AdmittanceController (compliance) | ImpedanceController | ForceController   <- F/T sensor, encoder
middle (1 kHz): CascadePositionController (P -> velocity PI) | MitController (kp, kd, q*, dq*, tau_ff)
inner (20 kHz): any CurrentController (FocPi)                                               <- phase currents, angle
plant:          ContPMSMSystem with Load::robot_joint (gear, link, gravity, friction, wall, external torque)
```

Joint controllers implement `gem::JointController::torque(measurement, command, dt)` and return a joint torque;
`JointBench` converts it to $`i_q^* = \tau/(N k_t \eta)`$ for the current loop and runs the joint controller every
`outer_divider` control periods. `tests/test_joint_control.cpp` checks each mode against theory: the cascade settles on
target under gravity (0.2 mrad), MIT mode renders $`k_p`$ (deflection τ/kp within 2 %) and sags under gravity by
$`g\sin q/k_p`$, impedance with gravity compensation renders K, compliance follows its virtual mass-spring-damper, force
control holds 5 N m against walls of 500–10,000 N m/rad (with enough damping; too little damping chatters at 1 kHz and
is stable at 4 kHz), and a current-based force estimate is biased by the gravity torque.
`examples/joint_control_demo.cpp` runs all modes on one joint with a wall and a push.

## Parameter identification

A datasheet starts a model; measurements finish it. `gem/identify.hpp` does both, header-only, with a small
Levenberg-Marquardt (`lsq_fit`) and linear least squares.

| function | data | identifies |
|---|---|---|
| `fit_sheet(sheet)` | the datasheet itself | one consistent motor: flux and torque saturation (`SynchronousMotor::kt_sat`) fitted to Kt, Ke, no-load speed, rated and peak points at once; Ke convention chosen by fit when unstated |
| `fit_rl(t, u, i)` | locked-rotor voltage step | R, L |
| `fit_flux(w, u, p)` | drive voltage at zero current, several speeds | flux |
| `fit_mechanics(t, w, T)` | acceleration and coast run | inertia, viscous and Coulomb friction |
| `fit_torque_map(points, init)` | dyno map: torque at held speed × current setpoint | flux, saturation, the drive's current-vector lag, losses |

`fit_torque_map` uses a closed-form steady state of the FOC drive (`steady_torque`). It equals the full simulation to
0.01 N m wherever the drive holds its current. Near the voltage limit a lagging FocPi loses the current; the closed
form then does not apply (`voltage_limited`, 90 % of the available voltage). `tests/test_identify.cpp` recovers every
parameter from simulated data: R and L exactly, flux within 0.3 %, inertia within 0.2 %, and flux, saturation and a
200 µs lag exactly from a 21-point map.

**Datasheets reconciled** (`examples/identify_demo`): the largest disagreement between a sheet and the motor built
from it drops, e.g. RobStride 06 26.7 % → 3.1 % (saturation 0.0037/A), CubeMars AK60-6 99.6 % → 13.3 % (its Ke is a
line-to-line RMS value, not 1/Kv), RobStride 04 33.4 % → 16.1 % (still inconsistent: no single motor fits it).

**A real motor** (U8Lite KV100 dyno; fit on 24 V, predict 36 V, RMSE as % of RMS torque):

| model | ≤ 10 A, 36 V | all currents, 36 V |
|---|---|---|
| datasheet only | 105 % | 118 % |
| fit: flux + losses | 30 % | 33 % |
| fit: + drive lag | 13 % (lag 461 µs) | 22 % |
| fit: + drive lag + saturation, full simulation | **11 %** | **14 %** |
| motor cookbook chapter 23 (lag measured from phase logs, 390 µs) | 13 % | 20 % |

Identified from the map alone, the flux (2.353 mWb at ≤ 10 A) is within 2 % of the value measured from the raw phase
logs (2.31 mWb). The fitted lag (461 µs) is longer than the measured 390 µs: the fit puts part of an effect the model
lacks into the lag. Fit on one condition, test on another, and compare fitted values with directly measured ones when
you can.

## Robot-actuator datasheets

`datasheet_library()` holds 15 sheets with every value as printed, its source, and the conventions it states or that
we had to assume (line-to-line or phase, RMS or peak, motor or output side). `to_motor(sheet)` gives the
`SynchronousMotor` (R and L per phase are half the line-to-line values; the magnet flux comes from the back-EMF
constant when the sheet states its convention, otherwise from the torque constant). `check_sheet(sheet)` compares
stated values with what the rest of the same sheet implies; `examples/datasheet_check.cpp` prints all of it and
simulates each sheet's no-load speed and rated torque.

| finding (2026-12-26) | sheets |
|---|---|
| internally consistent within 5–10 %, and GEM from the sheet alone reproduces no-load speed and rated torque within 4 % | RobStride 06; MyActuator RMD-X8 PRO V2 (rated torque exact, no-load −4 %) |
| Kt × peak current exceeds the peak torque by 16–33 %: torque constant falling at high current (saturation), so a linear model overestimates peak torque | all RobStride sheets |
| a printed unit is off by 1000: "0.095 Vrms/rpm" must mean 9.5 V per 1000 motor rpm (only then do Kt and the no-load speed agree) | RobStride 00, 01, 02 |
| no-load speed 23 % below what its back-EMF constant allows at 48 V | RobStride 05 |
| stated L/R is 65 % off R and L; Km 35 % off; and with its stated Kt the motor cannot reach its own rated point (3 N m at 490 rpm on 48 V) | CubeMars AK60-6 V3.0 |
| Ke matches neither the line-to-line peak nor the RMS reading within 15 % | CubeMars AK80-9 |
| no R, L or pole pairs: not simulatable from the sheet | Unitree GO-M8010-6 |
| block-commutation convention (Kt × Kv = 30000/π): sinusoidal FOC gives √3/2 of that Kt; no-load speed within 1.7 % | maxon EC 45 flat |

19 of 57 checks disagree by more than 15 %. Use a sheet to start an identification, not as a model.

## Validation against a real motor

`examples/u8_dyno_validation.cpp` runs the T-motor U8Lite KV100 dyno map (Hsieh, Yeon & Herr 2023: torque at held
speed × current setpoint, 24 V and 36 V) through the plant, the FOC drive and the sensor model. Motor parameters are
identified on 24 V only; 36 V is held out.

| GEM C++ core | 24 V (fit), ≤ 10 A | 36 V (held out), ≤ 10 A | 36 V, all currents (≤ 50 A) |
|---|---|---|---|
| ideal sensing | RMSE 0.164 N m (60 % of RMS) | 0.156 N m (55 %) | 0.813 N m (68 %) |
| + the drive's measured 0.39 ms angle lag (`encoder_delay_steps = 8`) | 0.018 N m (**7 %**) | 0.037 N m (**13 %**) | 0.216 N m (18 %) |

The core agrees with the real motor once the drive's angle lag is modelled, and matches the Python model of the motor
cookbook (chapter 23) on the same data. Above 10 A the remaining 18–21 % comes from the drive's current angle at high
current, which the logs do not resolve.

## Sensor delays

`SensorModel::encoder_delay_steps` and `current_delay_steps` delay the angle (and speed) and the phase currents by
whole control periods. At steady speed the controller sees its dq currents rotated by $`\omega_e(\tau_\theta - \tau_i)`$:
a late encoder makes the true current vector lag the q axis (torque falls with speed), a late current sample makes it
lead, and equal delays cancel in steady state. A late current sample also adds delay inside the current loop (0.4 ms
destabilizes a 3 kHz loop), a late encoder does not. A T-motor U8Lite KV100 on its drive showed a net 0.39 ms lag,
measured from dyno phase logs: at 1,000 rpm the current sits 53° off the q axis and 40 % of the torque is lost
(`tests/test_foc.cpp` reproduces the angle).

## Build and test

```bash
cmake -S cpp -B build/cpp && cmake --build build/cpp -j
python cpp/tools/make_golden.py build/golden          # needs gym_electric_motor installed
GEM_GOLDEN_DIR=build/golden ctest --test-dir build/cpp --output-on-failure
```

`test_gem_golden` replays trajectories written by the Python package (7 open-loop scenarios: PMSM and SynRM, constant,
polynomial and external-speed loads, interlocking times, dead time, the finite B6 bridge) and a closed-loop FOC run.
Agreement: 1e-9 relative or better in most scenarios, 1e-5 for a free-running polynomial load (GEM's adaptive solver
tolerance), 1e-6 A in closed loop. Without golden files the test is skipped.

## Not ported (yet)

DC motors, induction motors (SCIM, DFIM), externally excited synchronous and six-phase motors; one- to four-quadrant
DC converters; RC and AC supplies; random initialization; the Gymnasium environment layer (references, rewards,
constraints, visualization). The plant uses fixed-step RK4 (`substeps` per period) instead of an adaptive solver.
