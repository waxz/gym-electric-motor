// Does the gym-electric-motor C++ core agree with a real motor? T-motor U8Lite KV100 dyno map (Hsieh, Yeon, Herr
// 2023, github.com/thhsieh/U8-Kv100-Dyno-Data): torque at held speed x current setpoint, 24 V and 36 V.
// GEM: PMSM + continuous B6 bridge + FocPi (1 kHz bandwidth, 20 kHz) + constant-speed load, with and without the
// drive's measured 0.39 ms angle lag (an encoder delay of 8 periods). Motor parameters from motor-cookbook chapter 23,
// fitted on 24 V only; 36 V is held out. A loss b w is subtracted (b from the same chapter).
//
//   u8_dyno_validation <folder with avg_rpm24.csv, avg_trqNm24.csv, curr_setpoints24.csv and the 36 V files>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "gem/foc_pi.hpp"
#include "gem/sensors.hpp"
#include "gem/system.hpp"
using namespace gem;
static std::vector<std::vector<double>> csv(const std::string& p) {
  std::ifstream f(p);
  if (!f) { std::printf("cannot read %s\n", p.c_str()); std::exit(2); } std::vector<std::vector<double>> r; std::string l;
  while (std::getline(f, l)) { std::stringstream s(l); std::string c; std::vector<double> v; while (std::getline(s, c, ',')) v.push_back(std::stod(c)); r.push_back(v); }
  return r;
}
int main(int argc, char** argv) {
  if (argc < 2) {
    std::printf("usage: %s <U8-Kv100-Dyno-Data folder>\n", argv[0]);
    return 2;
  }
  const std::string D = argv[1];
  const double kt = 0.0728, p = 21, R = 0.186 / 2, L = 138e-6 / 2, psi = kt / (1.5 * p);
  const double b_low = 1.03e-3, b_all = 4.62e-3;   // ch23 M3 loss terms (<= 10 A fit, all-current fit)
  const double tau = 50e-6;
  SynchronousMotor mot{p, R, L, L, psi, 1e-4};
  for (int lag_on = 0; lag_on < 2; ++lag_on)
  for (int V : {24, 36}) {
    auto rpm = csv(D + "/avg_rpm" + std::to_string(V) + ".csv"), T = csv(D + "/avg_trqNm" + std::to_string(V) + ".csv"),
         I = csv(D + "/curr_setpoints" + std::to_string(V) + ".csv");
    double se_low = 0, ss_low = 0, se = 0, ss = 0; int n_low = 0, n = 0;
    for (size_t r = 0; r < rpm.size(); ++r) for (size_t c = 0; c < rpm[r].size(); ++c) {
      double w = rpm[r][c] * 2 * M_PI / 60, i = I[r][c];
      if (rpm[r][c] <= 50 || i <= 0) continue;
      SystemConfig cfg; cfg.tau = tau; cfg.u_sup = V; cfg.hold = VoltageHold::Abc; cfg.dead_time_steps = 1;
      ContPMSMSystem sys(mot, ContB6Bridge(tau), Load::constant_speed(w), cfg);
      SensorModel sm; sm.encoder_delay_steps = lag_on ? int(std::lround(0.39e-3 / tau)) : 0;  // 8 x 50 us = 0.40 ms
      FocPi foc(mot, {1000.0, tau, 1.5});
      sys.reset(); sm.reset(); foc.reset();
      double acc = 0; int k_acc = 0;
      for (int k = 0; k < 4000; ++k) {   // 0.2 s; average the last 0.1 s
        auto m = sm.sample(sys);
        sys.simulate(foc.update(m, CurrentReference{0.0, i}));
        if (k >= 2000) acc += sys.state().torque, ++k_acc;
      }
      double tq = acc / k_acc;
      double pl = std::max(tq - b_low * w, 0.0), pa = std::max(tq - b_all * w, 0.0), meas = T[r][c];
      if (i <= 10) se_low += (pl - meas) * (pl - meas), ss_low += meas * meas, ++n_low;
      se += (pa - meas) * (pa - meas), ss += meas * meas, ++n;
    }
    std::printf("%-22s %2d V: <= 10 A RMSE %.3f N m (%.0f %% of RMS %.3f, n=%d); all currents RMSE %.3f N m (%.0f %% of RMS, n=%d)%s\n",
                lag_on ? "GEM + 0.39 ms lag" : "GEM, ideal sensing", V, std::sqrt(se_low / n_low), 100 * std::sqrt(se_low / ss_low),
                std::sqrt(ss_low / n_low), n_low, std::sqrt(se / n), 100 * std::sqrt(se / ss), n, V == 36 ? "  <- held out" : "  (fit voltage)");
  }
}
