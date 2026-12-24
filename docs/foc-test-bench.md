# FOC test bench

*Source: [`examples/foc_test_bench/foc_test_bench.py`](https://github.com/waxz/gym-electric-motor/blob/master/examples/foc_test_bench/foc_test_bench.py).*

Test your own field-oriented current controller on one PMSM before it runs on hardware.

- **simulation step = control step**: `tau` is the PWM period (50 µs here), one `env.step` per controller call;
- **dynamometer**: `ConstantSpeedLoad` holds the speed;
- **firmware timing**: `DeadTimeProcessor(steps=1)` applies each action one period after the sample it was computed
  from. Without it, a loop tuned for 3 kHz at 20 kHz looks well damped but overshoots about 90 % with the real delay;
- **no episode termination**: `constraints=()`; the controller is responsible for limits.

```bash
python examples/foc_test_bench/foc_test_bench.py          # prints results, exits 1 if a check fails
python examples/foc_test_bench/foc_test_bench.py --plot
```

Replace `FOCController` with your controller (same `control()` interface) and the parameters with your motor's.
The checks (rise time, overshoot, steady torque against the voltage-limit theory) are a starting point for your own.

**Limits of this bench.** The converter is averaged (no ripple, no ADC sampling instant), and the dq voltage is held
constant over a step, so the extra half-period of angle advance a real inverter needs at high electrical speed is not
visible here. Use a finite converter with a smaller `tau`, or a plant that holds phase voltages, for those questions.
