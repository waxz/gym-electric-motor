// Example: test a C++ current controller on gym-electric-motor's PMSM in C++.
// Replace MyFoc with your controller (any gem::CurrentController), keep the bench.
#include <cstdio>

#include "gem/bench.hpp"
#include "gem/foc_pi.hpp"

int main() {
  using namespace gem;
  const SynchronousMotor motor{14, 0.17, 6e-5, 6e-5, 0.1 / 21, 1e-4};   // p, r_s, l_d, l_q, psi_p, j_rotor
  SystemConfig cfg;
  cfg.tau = 50e-6;                 // simulation step = control period (20 kHz)
  cfg.u_sup = 48.0;
  cfg.dead_time_steps = 1;         // the action computed from sample k acts in period k + 1, like firmware
  cfg.hold = VoltageHold::Abc;     // a real inverter: phase voltages held over the period
  ContPMSMSystem plant(motor, ContB6Bridge(cfg.tau, 0.5e-6), Load::constant_speed(300.0), cfg);

  SensorModel sensors;
  sensors.encoder_bits = 14;
  sensors.current_noise = 0.05;

  FocPi foc(motor, {1000.0, cfg.tau, 1.5});   // 1.5 periods of angle advance for an abc-holding inverter
  Bench bench(plant, sensors);
  Trace tr = bench.run(foc, [](double t) { return CurrentReference{0.0, t >= 0.01 ? 20.0 : 0.0}; }, 400);

  std::printf("t_ms,i_q_ref,i_d,i_q,torque\n");
  for (std::size_t k = 190; k < 260; ++k)
    std::printf("%.3f,%.1f,%.3f,%.3f,%.4f\n", tr.t[k] * 1e3, tr.i_q_ref[k], tr.i_d[k], tr.i_q[k], tr.torque[k]);
}
