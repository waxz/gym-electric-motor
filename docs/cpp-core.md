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
