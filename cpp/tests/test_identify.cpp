// Parameter identification: each estimator recovers known parameters from data the full simulation produced, and the
// steady-state drive model used for map fitting agrees with the full simulation.
#include <cmath>
#include <vector>

#include "check.hpp"
#include "gem/datasheet_sim.hpp"
#include "gem/identify.hpp"

using namespace gem;

// applies a fixed dq voltage (in the measured rotor frame): a locked-rotor voltage step
struct VoltageSource : CurrentController {
  Vec2 u{0, 0};
  Duty update(const Measurement& m, const CurrentReference&) override {
    const Vec3 abc = dq_to_abc(u, m.theta_e);
    Duty d;
    for (int k = 0; k < 3; ++k) d[k] = std::clamp(abc[k] / (m.u_dc / 2), -1.0, 1.0);
    return d;
  }
};

static SynchronousMotor rs06() {
  for (auto& s : datasheet_library())
    if (s.name == "RobStride 06") return to_motor(s);
  return {};
}

int main() {
  const SynchronousMotor truth = rs06();
  const double tau = 50e-6;
  SystemConfig cfg;
  cfg.tau = tau, cfg.u_sup = 48, cfg.hold = VoltageHold::Abc, cfg.dead_time_steps = 1;

  std::printf("least squares\n");
  {
    auto f = [](const std::vector<double>& x) { return std::vector<double>{10 * (x[1] - x[0] * x[0]), 1 - x[0]}; };
    auto r = lsq_fit(f, {-1.2, 1.0}, {-5, -5}, {5, 5}, {1, 1});
    CHECK(std::abs(r.x[0] - 1) < 1e-6 && std::abs(r.x[1] - 1) < 1e-6, "Rosenbrock minimum found (%.8f, %.8f) in %d iterations", r.x[0], r.x[1], r.iterations);
  }

  std::printf("R and L from a locked-rotor voltage step\n");
  {
    ContPMSMSystem sys(truth, ContB6Bridge(tau / 10), Load::constant_speed(0.0), [&] { auto c = cfg; c.tau = tau / 10; return c; }());
    SensorModel sm;
    VoltageSource src;
    src.u = {2.0, 0.0};
    sys.reset(), sm.reset();
    std::vector<double> t, u, i;
    for (int k = 0; k < 2000; ++k) {
      sys.simulate(src.update(sm.sample(sys), {}));
      t.push_back(sys.time()), u.push_back(sys.state().u_dq[0]), i.push_back(sys.state().i_dq[0]);
    }
    auto rl = fit_rl(t, u, i);
    CHECK(std::abs(rl.r / truth.r_s - 1) < 0.02 && std::abs(rl.l / truth.l_d - 1) < 0.05, "R %.4f (true %.4f) ohm, L %.1f (true %.1f) uH",
          rl.r, truth.r_s, 1e6 * rl.l, 1e6 * truth.l_d);
  }

  std::printf("flux from the drive's voltage at zero current\n");
  {
    std::vector<double> ws, uq;
    for (double w : {50.0, 150.0, 250.0, 350.0}) {
      ContPMSMSystem sys(truth, ContB6Bridge(tau), Load::constant_speed(w), cfg);
      SensorModel sm;
      FocPi foc(truth, {1000.0, tau, 1.5});
      sys.reset(), sm.reset(), foc.reset();
      double acc = 0;
      for (int k = 0; k < 2000; ++k) {
        sys.simulate(foc.update(sm.sample(sys), {0.0, 0.0}));
        if (k >= 1000) acc += std::hypot(sys.state().u_dq[0], sys.state().u_dq[1]) / 1000;
      }
      ws.push_back(w), uq.push_back(acc);
    }
    const double psi = fit_flux(ws, uq, truth.p);
    CHECK(std::abs(psi / truth.psi_p - 1) < 0.01, "psi %.6f (true %.6f) V s", psi, truth.psi_p);
  }

  std::printf("inertia and friction from an acceleration run\n");
  {
    const double J_load = 4e-4, b = 2e-4;
    ContPMSMSystem sys(truth, ContB6Bridge(tau), Load::polynomial(0.0, b, 0.0, J_load), cfg);
    SensorModel sm;
    FocPi foc(truth, {1000.0, tau, 1.5});
    sys.reset(), sm.reset(), foc.reset();
    std::vector<double> t, w, T;
    for (int k = 0; k < 16000; ++k) {
      const int ph = (k / 2000) % 4;   // accelerate, coast, brake, coast
      const double iq = ph == 0 ? 6.0 : ph == 2 ? -3.0 : 0.0;
      sys.simulate(foc.update(sm.sample(sys), {0.0, iq}));
      if (k % 10 == 0) t.push_back(sys.time()), w.push_back(sys.state().omega), T.push_back(sys.state().torque);
    }
    auto mf = fit_mechanics(t, w, T);
    const double J = J_load + truth.j_rotor;
    CHECK(std::abs(mf.j / J - 1) < 0.02 && std::abs(mf.b / b - 1) < 0.1, "J %.3e (true %.3e) kg m^2, b %.2e (true %.2e)", mf.j, J, mf.b, b);
  }

  std::printf("torque map: steady-state model vs full simulation, then the fit\n");
  {
    SynchronousMotor m = truth;
    m.kt_sat = 0.004;          // 20 % torque-constant loss at 50 A
    const int delay = 4;       // 0.2 ms encoder delay
    const double c = 0.02, bl = 1e-4;
    SteadyModel model{m, delay * tau, c, bl};
    std::vector<MapPoint> pts;
    double se = 0, ss = 0;
    for (double rpm : {300.0, 800.0, 1400.0, 2000.0, 2400.0, 2800.0})
      for (double I : {5.0, 15.0, 30.0, 50.0}) {
        const double w = rpm * 2 * M_PI / 60;
        if (voltage_limited(model, w, I, 48)) continue;   // the closed form applies where the drive holds its current
        const double t_sim = std::max(0.0, simulate_held_torque(m, w, I, 48, delay) - c - bl * w);
        const double t_ss = steady_torque(model, w, I, 48);
        se += (t_ss - t_sim) * (t_ss - t_sim), ss += t_sim * t_sim;
        pts.push_back({w, I, 48, t_sim});
      }
    const double agree = std::sqrt(se / ss);
    std::printf("  %zu map points where the drive holds its current\n", pts.size());
    CHECK(agree < 0.03, "closed-form steady state vs full simulation: RMSE %.1f %% of RMS torque", 100 * agree);
    SteadyModel init{truth, 0, 0, 0};
    init.motor.psi_p *= 1.2;   // start 20 % off
    auto fit = fit_torque_map(pts, init);
    CHECK(std::abs(fit.model.motor.psi_p / m.psi_p - 1) < 0.03, "psi %.6f (true %.6f)", fit.model.motor.psi_p, m.psi_p);
    CHECK(std::abs(fit.model.motor.kt_sat / m.kt_sat - 1) < 0.25, "kt_sat %.5f (true %.5f) /A", fit.model.motor.kt_sat, m.kt_sat);
    CHECK(std::abs(fit.model.td / model.td - 1) < 0.25, "td %.0f us (true %.0f us)", 1e6 * fit.model.td, 1e6 * model.td);
    CHECK(fit.rmse < 0.03 * fit.rms, "fit RMSE %.3f N m (%.1f %% of RMS)", fit.rmse, 100 * fit.rmse / fit.rms);
  }

  std::printf("datasheet reconciliation\n");
  {
    for (auto& s : datasheet_library()) {
      if (s.name != "RobStride 06" && s.name != "RobStride 04") continue;
      auto f = fit_sheet(s);
      CHECK(f.max_after < f.max_before, "%s: largest disagreement %.1f %% -> %.1f %% (kt_sat %.4f /A)", s.name.c_str(),
            100 * f.max_before, 100 * f.max_after, f.motor.kt_sat);
    }
  }
  return CHECK_DONE();
}
