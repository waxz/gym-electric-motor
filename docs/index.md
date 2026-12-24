# gym-electric-motor (waxz fork)

A fork of [upb-lea/gym-electric-motor](https://github.com/upb-lea/gym-electric-motor) for testing motor controllers
and simulating robot-joint actuators.

| | |
|---|---|
| [Motor cookbook](motor-cookbook/) | motors, drives and control from beginner to PhD level: 24 chapters with self-checking demos, validation against real drives, and the joint control stack |
| [C++ core](cpp-core.html) | header-only C++ port of the synchronous-motor simulation: test C++ FOC and joint controllers (MIT mode, impedance, compliance, force) |
| [FOC test bench](foc-test-bench.html) | test a current controller on one motor, simulation step = control step |
| [Repository](https://github.com/waxz/gym-electric-motor) | source, examples and CI |
| [Upstream documentation](https://upb-lea.github.io/gym-electric-motor/) | the Python package's API reference (Sphinx, built from this folder's `.rst` files) |

Selected results from the cookbook:
- [How much of a motor a robot simulator needs](motor-cookbook/17-simulating-a-motor.html)
- [How accurate an FOC simulator is against real motors](motor-cookbook/23-foc-simulator.html)
- [The joint control stack, with plots](motor-cookbook/24-joint-control-stack.html)
