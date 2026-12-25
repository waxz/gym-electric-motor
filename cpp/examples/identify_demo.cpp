// Parameter identification, end to end:
//   1. every datasheet in the library reconciled into one consistent motor (flux + torque saturation fitted to all of
//      the sheet's numbers at once)
//   2. a real motor: the T-motor U8Lite KV100 dyno map (Hsieh, Yeon, Herr 2023). Start from its datasheet, fit flux,
//      saturation, the drive's current-vector lag and losses on 24 V, predict the held-out 36 V map with the
//      closed-form model and with the full simulation (plant + FOC drive + encoder delay).
//
//   identify_demo [U8-Kv100-Dyno-Data folder]      (part 2 is skipped without it)
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "gem/datasheet_sim.hpp"
#include "gem/identify.hpp"

using namespace gem;

static std::vector<std::vector<double>> csv(const std::string& p) {
  std::ifstream f(p);
  std::vector<std::vector<double>> r;
  std::string l;
  while (std::getline(f, l)) {
    std::stringstream s(l);
    std::string c;
    std::vector<double> v;
    while (std::getline(s, c, ',')) v.push_back(std::stod(c));
    r.push_back(v);
  }
  return r;
}
static std::vector<MapPoint> load_map(const std::string& dir, int V) {
  auto rpm = csv(dir + "/avg_rpm" + std::to_string(V) + ".csv"), T = csv(dir + "/avg_trqNm" + std::to_string(V) + ".csv"),
       I = csv(dir + "/curr_setpoints" + std::to_string(V) + ".csv");
  std::vector<MapPoint> pts;
  for (std::size_t r = 0; r < rpm.size(); ++r)
    for (std::size_t c = 0; c < rpm[r].size(); ++c)
      if (rpm[r][c] > 50 && I[r][c] > 0) pts.push_back({rpm[r][c] * 2 * M_PI / 60, I[r][c], double(V), T[r][c]});
  return pts;
}
static std::vector<MapPoint> upto(const std::vector<MapPoint>& v, double imax) {
  std::vector<MapPoint> o;
  for (auto& p : v) if (p.i_cmd <= imax) o.push_back(p);
  return o;
}
// full simulation of the map with the identified model (encoder delay rounded to whole 50 us periods)
static double sim_rmse(const SteadyModel& s, const std::vector<MapPoint>& pts, double* rms) {
  const double tau = 50e-6;
  const int delay = int(std::lround(s.td / tau));
  double se = 0, ss = 0;
  for (auto& p : pts) {
    const double t = std::max(0.0, simulate_held_torque(s.motor, p.w, p.i_cmd, p.u_dc, delay, tau) - s.loss_c - s.loss_b * p.w);
    se += (t - p.torque) * (t - p.torque), ss += p.torque * p.torque;
  }
  *rms = std::sqrt(ss / pts.size());
  return std::sqrt(se / pts.size());
}

int main(int argc, char** argv) {
  std::printf("1. datasheets reconciled: largest disagreement with the sheet's own numbers, before -> after\n");
  std::printf("   %-38s %8s %8s %9s %10s %s\n", "sheet", "before", "after", "flux", "kt_sat/A", "Ke read as");
  ActuatorSheet u8sheet;
  for (auto& s : datasheet_library()) {
    if (s.name.find("U8Lite") != std::string::npos) u8sheet = s;
    if (!s.simulatable()) continue;
    auto f = fit_sheet(s);
    if (f.before.empty()) continue;
    const double dpsi = f.motor.psi_p / to_motor(s).psi_p - 1;
    std::printf("   %-38s %7.1f%% %7.1f%% %+8.1f%% %10.4f %s\n", s.name.c_str(), 100 * f.max_before, 100 * f.max_after, 100 * dpsi,
                f.motor.kt_sat, s.ke_krpm <= 0 ? "-" : f.ke_used == KeConvention::LineRms ? "line RMS" : "line peak");
  }
  if (argc < 2) {
    std::printf("\n2. skipped: pass the U8-Kv100-Dyno-Data folder\n");
    return 0;
  }
  std::printf("\n2. T-motor U8Lite KV100: identify on the 24 V map, predict the held-out 36 V map\n");
  auto m24 = load_map(argv[1], 24), m36 = load_map(argv[1], 36);
  SteadyModel sheet{to_motor(u8sheet), 0, 0, 0};
  double rms = 0;
  std::printf("   %-52s %-12s %-12s %-14s %s\n", "model", "24 V (fit)", "36 V model", "36 V full sim", "parameters");
  auto row = [&](const char* name, const SteadyModel& s, const std::vector<MapPoint>& a, const std::vector<MapPoint>& b) {
    double r24 = 0, r36 = 0, rs = 0;
    const double e24 = map_rmse(s, a, &r24), e36 = map_rmse(s, b, &r36), es = sim_rmse(s, b, &rs);
    std::printf("   %-52s %5.3f (%2.0f%%) %5.3f (%2.0f%%) %5.3f (%3.0f%%)  psi %.3f mWb, kt_sat %.4f/A, td %3.0f us, loss %.3f + %.2e w\n",
                name, e24, 100 * e24 / r24, e36, 100 * e36 / r36, es, 100 * es / rs, 1e3 * s.motor.psi_p, s.motor.kt_sat,
                1e6 * s.td, s.loss_c, s.loss_b);
    return e36 / r36;
  };
  (void)rms;
  for (double imax : {50.0, 10.0}) {
    auto a = upto(m24, imax), b = upto(m36, imax);
    std::printf("   setpoints <= %.0f A (%zu points at 24 V, %zu at 36 V), RMSE in N m (%% of RMS torque):\n", imax, a.size(), b.size());
    row("datasheet only (Kv, R, L, p)", sheet, a, b);
    MapFitOptions o;
    o.sat = o.td = false;
    row("fit: flux + losses", fit_torque_map(a, sheet, o).model, a, b);
    o.td = true;
    row("fit: flux + losses + drive lag", fit_torque_map(a, sheet, o).model, a, b);
    row("fit: flux + losses + drive lag + saturation", fit_torque_map(a, sheet).model, a, b);
  }
  std::printf("   (motor-cookbook chapter 23, lag measured from phase logs: 13 %% at <= 10 A, 20 %% at all currents)\n");
  return 0;
}
