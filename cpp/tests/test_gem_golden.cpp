// Replays gym-electric-motor's golden trajectories (tools/make_golden.py) on the C++ core and compares every state.
// Usage: test_gem_golden GOLDEN_DIR   (exit code 77 = skipped when the directory is missing)
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "gem/bench.hpp"
#include "gem/foc_pi.hpp"
#include "gem/system.hpp"

namespace fs = std::filesystem;
using namespace gem;

static const char* kCols[] = {"omega", "torque", "i_a", "i_b", "i_c", "i_sd", "i_sq",
                              "u_a", "u_b", "u_c", "u_sd", "u_sq", "epsilon", "u_sup"};
constexpr int kNState = 14;

static std::map<std::string, std::string> read_params(const fs::path& p) {
  std::map<std::string, std::string> m;
  std::ifstream f(p);
  std::string line;
  while (std::getline(f, line)) {
    auto e = line.find('=');
    if (e != std::string::npos) m[line.substr(0, e)] = line.substr(e + 1);
  }
  return m;
}
static std::vector<std::vector<double>> read_csv(const fs::path& p) {
  std::vector<std::vector<double>> rows;
  std::ifstream f(p);
  std::string line;
  while (std::getline(f, line)) {
    std::vector<double> r;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) r.push_back(std::stod(cell));
    rows.push_back(r);
  }
  return rows;
}
static double num(const std::map<std::string, std::string>& m, const std::string& k) { return std::stod(m.at(k)); }

static SynchronousMotor motor_of(const std::map<std::string, std::string>& P) {
  return {num(P, "motor_p"), num(P, "motor_r_s"), num(P, "motor_l_d"), num(P, "motor_l_q"), num(P, "motor_psi_p"),
          num(P, "motor_j_rotor")};
}
static Load load_of(const std::map<std::string, std::string>& P) {
  const std::string k = P.at("load");
  if (k == "constant") return Load::constant_speed(num(P, "load_omega"));
  if (k == "polynomial")
    return Load::polynomial(num(P, "load_a"), num(P, "load_b"), num(P, "load_c"), num(P, "load_j_load"));
  const double o = num(P, "load_offset"), a = num(P, "load_amplitude"), f = num(P, "load_frequency");
  return Load::external([=](double t) { return o + a * std::sin(2 * M_PI * f * t); }, num(P, "tau"));
}
static SystemConfig config_of(const std::map<std::string, std::string>& P) {
  SystemConfig c;
  c.tau = num(P, "tau");
  c.u_sup = num(P, "u_sup");
  c.dead_time_steps = int(num(P, "dead_time_steps"));
  c.substeps = 20;
  return c;
}
static std::array<double, kNState> flat(const State& s) {
  return {s.omega, s.torque, s.i_abc[0], s.i_abc[1], s.i_abc[2], s.i_dq[0], s.i_dq[1],
          s.u_abc[0], s.u_abc[1], s.u_abc[2], s.u_dq[0], s.u_dq[1], s.epsilon, s.u_sup};
}

// returns the worst error relative to each column's largest magnitude
template <class Sys, class ActionOf>
static double replay(Sys sys, const std::vector<std::vector<double>>& rows, int na, ActionOf action_of,
                     const std::string& name) {
  std::array<double, kNState> err{}, scale{};
  for (const auto& r : rows)
    for (int j = 0; j < kNState; ++j) scale[j] = std::max(scale[j], std::abs(r[na + j]));
  auto cmp = [&](const State& s, const std::vector<double>& r) {
    auto v = flat(s);
    for (int j = 0; j < kNState; ++j) {
      double d = v[j] - r[na + j];
      if (j == 12) d = std::remainder(d, 2 * M_PI);
      err[j] = std::max(err[j], std::abs(d));
    }
  };
  cmp(sys.reset(), rows[0]);
  for (std::size_t k = 1; k < rows.size(); ++k) cmp(sys.simulate(action_of(rows[k])), rows[k]);
  double worst = 0;
  std::printf("  %-26s", name.c_str());
  for (int j : {0, 1, 5, 6, 2, 10, 11, 12}) {
    const double rel = scale[j] > 0 ? err[j] / scale[j] : err[j];
    worst = std::max(worst, rel);
    std::printf(" %s %.1e", kCols[j], rel);
  }
  for (int j = 0; j < kNState; ++j) worst = std::max(worst, scale[j] > 0 ? err[j] / scale[j] : err[j]);
  std::printf("\n");
  return worst;
}

int main(int argc, char** argv) {
  const char* env = std::getenv("GEM_GOLDEN_DIR");
  const fs::path dir = argc > 1 ? fs::path(argv[1]) : env ? fs::path(env) : fs::path();
  if (dir.empty() || !fs::exists(dir)) {
    std::printf("skipped: no golden directory (run tools/make_golden.py DIR, set GEM_GOLDEN_DIR)\n");
    return 77;
  }
  // relative to each column's largest magnitude. GEM integrates with scipy dopri5 (rtol 1e-6): over 2000 steps of a
  // free-running load its own error reaches ~1e-5; most scenarios agree to 1e-9 or better.
  const double tol = 5e-5;
  int fails = 0, n = 0;
  std::printf("relative errors (worst over the trajectory / largest |value| of the column):\n");
  for (const auto& e : fs::directory_iterator(dir)) {
    if (e.path().extension() != ".params") continue;
    const auto P = read_params(e.path());
    auto rows = read_csv(fs::path(e.path()).replace_extension(".csv"));
    const std::string name = e.path().stem().string();
    double worst;
    if (P.at("converter") == "finite") {
      FinitePMSMSystem sys(motor_of(P), FiniteB6Bridge(num(P, "tau"), num(P, "interlocking_time")), load_of(P),
                           config_of(P));
      worst = replay(sys, rows, 1, [](const std::vector<double>& r) { return int(std::lround(r[0])); }, name);
    } else {
      ContPMSMSystem sys(motor_of(P), ContB6Bridge(num(P, "tau"), num(P, "interlocking_time")), load_of(P),
                         config_of(P));
      worst = replay(sys, rows, 3, [](const std::vector<double>& r) { return Vec3{r[0], r[1], r[2]}; }, name);
    }
    ++n;
    if (!(worst < tol)) { std::printf("    FAIL: %.2e >= %.0e\n", worst, tol); ++fails; }
    if (P.count("foc_bandwidth_hz")) {   // closed loop: C++ FocPi on the C++ plant vs the Python FOC on GEM
      ContPMSMSystem sys(motor_of(P), ContB6Bridge(num(P, "tau")), load_of(P), config_of(P));
      FocPi foc(motor_of(P), {num(P, "foc_bandwidth_hz"), num(P, "tau"), 1.0});
      const int settle = int(num(P, "foc_settle"));
      const double iq = num(P, "foc_i_q_ref");
      Bench bench(sys);
      auto tr = bench.run(foc, [&](double t) { return CurrentReference{0, t >= settle * num(P, "tau") - 1e-12 ? iq : 0}; },
                          int(rows.size()) - 1);
      double e_cl = 0;
      for (std::size_t k = 1; k < rows.size(); ++k)
        e_cl = std::max({e_cl, std::abs(tr.i_d[k - 1] - rows[k][3 + 5]), std::abs(tr.i_q[k - 1] - rows[k][3 + 6])});
      std::printf("  %-26s closed loop: max |C++ FocPi on C++ plant - Python FOC on GEM| = %.2e A\n", "", e_cl);
      ++n;
      if (!(e_cl < 1e-3)) { std::printf("    FAIL\n"); ++fails; }
    }
  }
  std::printf("%d/%d checks passed\n", n - fails, n);
  return fails ? 1 : (n ? 0 : 77);
}
