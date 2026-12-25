// Operating points of a datasheet motor simulated with the GEM core: FOC drive (FocPi, 1 kHz bandwidth, 20 kHz,
// i_d = 0, voltage limit u_dc/sqrt(3), one period of computation delay), continuous B6 bridge, abc voltage hold.
// Used by examples/datasheet_check.cpp and tests/test_datasheet.cpp.
#pragma once
#include <cmath>

#include "gem/datasheet.hpp"
#include "gem/foc_pi.hpp"
#include "gem/sensors.hpp"
#include "gem/system.hpp"

namespace gem {

// Steady speed with i_q* held at i_cmd, against a viscous load that dissipates the no-load current's torque at the
// sheet's no-load speed (or nothing): the speed where the voltage limit leaves just enough current for the friction.
inline double simulate_noload_rpm(const ActuatorSheet& s, double i_cmd) {
  const SynchronousMotor m = to_motor(s);
  const double tau = 50e-6, w_guess = s.n_noload > 0 ? s.n_noload * s.gear * 2 * M_PI / 60 : 300.0;
  const double t_fric = s.i_noload > 0 ? kt_motor_peak(s) * to_peak(s, s.i_noload) : 1e-3 * m.torque({0, i_cmd});
  SystemConfig cfg;
  cfg.tau = tau, cfg.u_sup = s.u_rated, cfg.hold = VoltageHold::Abc, cfg.dead_time_steps = 1;
  ContPMSMSystem sys(m, ContB6Bridge(tau), Load::polynomial(0.0, t_fric / w_guess, 0.0, 0.0), cfg);
  SensorModel sm;
  FocPi foc(m, {1000.0, tau, 1.5});
  sys.reset(), sm.reset(), foc.reset();
  // run until the speed settles (change < 0.01 % over 50 ms), at most 20 s
  double w_prev = -1;
  for (int k = 1; k <= 400000; ++k) {
    sys.simulate(foc.update(sm.sample(sys), {0.0, i_cmd}));
    if (k % 1000 == 0) {
      const double w = sys.state().omega;
      if (std::abs(w - w_prev) < 1e-4 * std::abs(w)) break;
      w_prev = w;
    }
  }
  return sys.state().omega * 60 / (2 * M_PI) / s.gear;
}

// Mean torque at the output with the shaft held at the rated speed and i_q* = rated current.
inline double simulate_rated_torque(const ActuatorSheet& s) {
  const SynchronousMotor m = to_motor(s);
  const double tau = 50e-6;
  SystemConfig cfg;
  cfg.tau = tau, cfg.u_sup = s.u_rated, cfg.hold = VoltageHold::Abc, cfg.dead_time_steps = 1;
  ContPMSMSystem sys(m, ContB6Bridge(tau), Load::constant_speed(s.n_rated * s.gear * 2 * M_PI / 60), cfg);
  SensorModel sm;
  FocPi foc(m, {1000.0, tau, 1.5});
  sys.reset(), sm.reset(), foc.reset();
  double t = 0;
  for (int k = 0; k < 6000; ++k) {
    sys.simulate(foc.update(sm.sample(sys), {0.0, to_peak(s, s.i_rated)}));
    if (k >= 4000) t += sys.state().torque / 2000;
  }
  return t * s.gear;
}

// Mean shaft torque (motor side, before losses) with the shaft held at w (rad/s) and i_q* = i_cmd, through the drive
// with the encoder `encoder_delay_steps` periods late (the current-vector lag of a real drive). This is what a dyno
// point measures; gem/identify.hpp fits its closed form to such points.
inline double simulate_held_torque(const SynchronousMotor& m, double w, double i_cmd, double u_dc, int encoder_delay_steps = 0,
                                   double tau = 50e-6) {
  SystemConfig cfg;
  cfg.tau = tau, cfg.u_sup = u_dc, cfg.hold = VoltageHold::Abc, cfg.dead_time_steps = 1;
  ContPMSMSystem sys(m, ContB6Bridge(tau), Load::constant_speed(w), cfg);
  SensorModel sm;
  sm.encoder_delay_steps = encoder_delay_steps;
  FocPi foc(m, {1000.0, tau, 1.5});
  sys.reset(), sm.reset(), foc.reset();
  const int n = int(0.1 / tau), avg = n / 2;
  double t = 0;
  for (int k = 0; k < n; ++k) {
    sys.simulate(foc.update(sm.sample(sys), {0.0, i_cmd}));
    if (k >= n - avg) t += sys.state().torque / avg;
  }
  return t;
}

}  // namespace gem
