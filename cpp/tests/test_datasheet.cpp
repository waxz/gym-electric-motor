// Datasheet library: conversions to GEM parameters, the consistency checks, and the simulator against sheets whose
// conventions are fully stated (maxon: Kt x Kv = 30000/pi; RobStride 06: Ke in V_rms line-to-line, Kt per A_rms).
#include <cmath>
#include <string>

#include "check.hpp"
#include "gem/datasheet_sim.hpp"

using namespace gem;

static ActuatorSheet find(const std::string& key) {
  for (auto& s : datasheet_library())
    if (s.name.find(key) != std::string::npos) return s;
  return {};
}
static double check_value(const ActuatorSheet& s, const std::string& what) {
  for (auto& c : check_sheet(s))
    if (c.what.find(what) != std::string::npos) return c.rel_error();
  return NAN;
}

int main() {
  std::printf("library\n");
  auto lib = datasheet_library();
  bool sourced = true;
  for (auto& s : lib) sourced &= !s.source.empty();
  CHECK(lib.size() >= 15 && sourced, "%zu sheets, each with its source", lib.size());

  std::printf("conversion\n");
  auto rs06 = find("RobStride 06");
  auto m = to_motor(rs06);
  CHECK(std::abs(m.r_s - rs06.r_ll / 2) < 1e-12 && std::abs(m.l_d - rs06.l_ll / 2) < 1e-15, "R, L per phase = line-to-line / 2");
  // Ke line-to-line RMS -> phase peak: e_ph,pk = sqrt(2/3) Ke_ll,rms = p psi omega
  const double ke_si = rs06.ke_krpm / (1000 * 2 * M_PI / 60);
  CHECK(std::abs(m.psi_p - std::sqrt(2.0 / 3.0) * ke_si / m.p) < 1e-12, "psi from Ke (line-to-line RMS): %.6f V s", m.psi_p);
  auto ak = find("AK10-9");
  auto ma = to_motor(ak);
  CHECK(std::abs(1.5 * ma.p * ma.psi_p - kt_motor_peak(ak)) < 1e-12, "Ke convention not stated: psi from Kt (1.5 p psi = Kt)");
  CHECK(!find("GO-M8010").simulatable(), "a sheet without R, L, pole pairs is not simulatable");

  std::printf("consistency checks\n");
  auto mx = find("maxon");
  CHECK(std::abs(check_value(mx, "Kt from the back-EMF") - (std::sqrt(3.0) / 2 - 1)) < 0.01,
        "maxon: sinusoidal Kt from Kv is sqrt(3)/2 of the block-commutation Kt (%.1f %%)", 100 * check_value(mx, "Kt from the back-EMF"));
  CHECK(std::abs(check_value(rs06, "Kt from the back-EMF")) < 0.05, "RobStride 06: Kt agrees with Ke (%+.1f %%)",
        100 * check_value(rs06, "Kt from the back-EMF"));
  CHECK(check_value(rs06, "peak torque") > 0.15, "RobStride 06: Kt x peak current exceeds the peak torque (saturation), %+.0f %%",
        100 * check_value(rs06, "peak torque"));
  CHECK(std::abs(check_value(find("AK60-6"), "electrical time constant")) > 0.5, "AK60-6: stated L/R contradicts R and L");

  std::printf("simulation from the sheet\n");
  const double n_mx = simulate_noload_rpm(mx, to_peak(mx, mx.i_rated));
  CHECK(std::abs(n_mx - mx.n_noload) / mx.n_noload < 0.03, "maxon no-load speed %.0f rpm vs %.0f rpm", n_mx, mx.n_noload);
  const double n_rs = simulate_noload_rpm(rs06, to_peak(rs06, rs06.i_rated));
  CHECK(std::abs(n_rs - rs06.n_noload) / rs06.n_noload < 0.05, "RobStride 06 no-load speed %.0f rpm vs %.0f rpm", n_rs, rs06.n_noload);
  const double t_rs = simulate_rated_torque(rs06);
  CHECK(std::abs(t_rs - rs06.t_rated) / rs06.t_rated < 0.05, "RobStride 06 rated torque %.2f N m vs %.2f N m", t_rs, rs06.t_rated);
  return CHECK_DONE();
}
