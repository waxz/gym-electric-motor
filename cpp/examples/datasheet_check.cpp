// Robot-actuator datasheets: do they agree with themselves, and does the simulator, built from the sheet alone,
// reproduce the sheet's own operating points?
//   1. consistency checks of every sheet in gem/datasheet.hpp (stated value vs the value the rest of the sheet implies)
//   2. GEM simulation from the sheet: no-load speed at the rated supply (FOC, i_d = 0, voltage limit u_dc/sqrt(3)),
//      and the torque at the rated speed and rated current
// Output: a table per sheet. Large disagreements point at a convention the sheet does not state, or at an error.
#include <cmath>
#include <cstdio>

#include "gem/datasheet_sim.hpp"

using namespace gem;

int main() {
  int n_checks = 0, n_bad = 0;
  for (const auto& s : datasheet_library()) {
    std::printf("\n%s  (%s)\n", s.name.c_str(), s.source.c_str());
    if (!s.assumed.empty()) std::printf("  assumed: %s\n", s.assumed.c_str());
    for (const auto& c : check_sheet(s)) {
      const bool bad = std::abs(c.rel_error()) > 0.15;
      n_checks++, n_bad += bad;
      std::printf("  %-46s stated %9.3f  implied %9.3f  %+6.1f %%%s\n", c.what.c_str(), c.stated, c.implied,
                  100 * c.rel_error(), bad ? "   <- inconsistent (> 15 %)" : "");
    }
    if (!s.simulatable()) {
      std::printf("  not simulatable from the sheet (missing pole pairs, R or L)\n");
      continue;
    }
    const SynchronousMotor m = to_motor(s);
    std::printf("  GEM motor: p %.0f, R %.4f ohm, L %.1f uH (per phase), psi %.5f V s, Kt %.4f N m/A_pk (motor side)\n",
                m.p, m.r_s, 1e6 * m.l_d, m.psi_p, 1.5 * m.p * m.psi_p);
    if (s.n_noload > 0) {
      const double i_cmd = s.i_rated > 0 ? to_peak(s, s.i_rated) : 5.0;
      const double n = simulate_noload_rpm(s, i_cmd);
      std::printf("  GEM no-load speed at %.0f V: %.0f rpm (sheet %.0f rpm, %+.1f %%)\n", s.u_rated, n, s.n_noload,
                  100 * (n - s.n_noload) / s.n_noload);
    }
    if (s.n_rated > 0 && s.i_rated > 0 && s.t_rated > 0) {
      const double t = simulate_rated_torque(s);
      std::printf("  GEM torque at the rated speed %.0f rpm and rated current: %.2f N m (sheet %.2f N m, %+.1f %%)\n",
                  s.n_rated, t, s.t_rated, 100 * (t - s.t_rated) / s.t_rated);
    }
  }
  std::printf("\n%d of %d sheet checks disagree by more than 15 %%\n", n_bad, n_checks);
}
