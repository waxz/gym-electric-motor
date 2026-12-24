// Joint-level controllers on the FOC drive: each test checks the controller's defining property against theory.
#include <algorithm>
#include <cmath>
#include <numeric>

#include "check.hpp"
#include "gem/foc_pi.hpp"
#include "gem/joint_control.hpp"

using namespace gem;

static const SynchronousMotor kMotor{14, 0.17, 6e-5, 6e-5, 0.1 / 21, 1e-4};   // 48 V QDD motor (example values)
static constexpr double kTau = 50e-6;

static JointBench bench(Load::JointParams jp, FocPi& foc, JointSensors js = {}, int outer_divider = 20) {
  SystemConfig c;
  c.tau = kTau; c.u_sup = 48; c.dead_time_steps = 1; c.hold = VoltageHold::Abc;
  SensorModel s;
  s.encoder_bits = 14;
  JointBenchConfig bc;
  bc.outer_divider = outer_divider;
  return JointBench(ContPMSMSystem(kMotor, ContB6Bridge(kTau), Load::robot_joint(jp), c), foc, s, js, bc);
}
static double tail_mean(const std::vector<double>& v, double frac = 0.1) {
  const std::size_t n = std::max<std::size_t>(1, std::size_t(v.size() * frac));
  return std::accumulate(v.end() - n, v.end(), 0.0) / n;
}
static double tail_std(const std::vector<double>& v, double frac = 0.1) {
  const std::size_t n = std::max<std::size_t>(2, std::size_t(v.size() * frac));
  const double m = tail_mean(v, frac);
  double s = 0;
  for (auto it = v.end() - n; it != v.end(); ++it) s += (*it - m) * (*it - m);
  return std::sqrt(s / n);
}

int main() {
  FocPi foc(kMotor, {1000.0, kTau, 1.5});

  std::printf("cascade position control (P -> velocity PI): 0 -> 0.5 rad with gravity and friction\n");
  {
    Load::JointParams jp;
    jp.gravity_torque = 2.94; jp.viscous = 0.05; jp.coulomb = 0.3;
    CascadePositionController ctl({30.0, 1.5, 15.0, 30.0});
    auto tr = bench(jp, foc).run(ctl, [](double t) { JointCommand c; c.q = t > 0.05 ? 0.5 : 0.0; return c; }, 1.5);
    const double over = (*std::max_element(tr.q.begin(), tr.q.end()) - 0.5) / 0.5 * 100;
    std::size_t k90 = 0;
    while (k90 < tr.q.size() && tr.q[k90] < 0.45) ++k90;
    std::printf("  rise to 90 %% in %.0f ms, overshoot %.1f %%, final error %.2f mrad\n", (tr.t[k90] - 0.05) * 1e3, over,
                (tail_mean(tr.q) - 0.5) * 1e3);
    CHECK(std::abs(tail_mean(tr.q) - 0.5) < 2e-3, "settles on the target despite gravity and friction (integral action)");
    CHECK(over < 15.0, "overshoot below 15 %%");
  }

  std::printf("MIT mode: kp = 60 N m/rad, kd = 1.5, external torque 3 N m, no gravity\n");
  {
    Load::JointParams jp;
    jp.external_torque = [](double t) { return t > 0.2 ? 3.0 : 0.0; };
    MitController mit;
    auto tr = bench(jp, foc).run(mit, [](double) { JointCommand c; c.kp = 60; c.kd = 1.5; return c; }, 1.0);
    const double defl = tail_mean(tr.q);
    std::printf("  steady deflection %.4f rad (theory tau / kp = %.4f)\n", defl, 3.0 / 60);
    CHECK(std::abs(defl / (3.0 / 60) - 1) < 0.02, "the joint renders stiffness kp (deflection tau / kp within 2 %%)");
  }

  std::printf("impedance vs MIT under gravity: q* = 0.6 rad, K = kp = 60, external torque 2 N m\n");
  {
    Load::JointParams jp;
    jp.gravity_torque = 2.94; jp.viscous = 0.05; jp.q0 = 0.6;
    jp.external_torque = [](double t) { return t > 0.5 ? 2.0 : 0.0; };
    MitController mit;
    auto cmd = [](double) { JointCommand c; c.q = 0.6; c.kp = 60; c.kd = 1.5; return c; };
    auto t_mit = bench(jp, foc).run(mit, cmd, 1.0);
    ImpedanceController imp({60.0, 1.5, JointModel{2.94, 0.05, 0, 0}});
    auto t_imp = bench(jp, foc).run(imp, cmd, 1.0);
    const std::size_t k0 = std::size_t(0.45 / (20 * kTau));
    const double sag = t_mit.q[k0] - 0.6, d_mit = tail_mean(t_mit.q) - t_mit.q[k0], d_imp = tail_mean(t_imp.q) - 0.6;
    std::printf("  MIT: gravity sag %.4f rad (theory -g sin(q)/kp = %.4f), then %.4f per 2 N m\n", sag,
                -2.94 * std::sin(0.6) / 60, d_mit);
    std::printf("  impedance with gravity compensation: no sag (%.4f rad at 0.45 s), deflection %.4f rad (2/K = %.4f)\n",
                t_imp.q[k0] - 0.6, d_imp, 2.0 / 60);
    CHECK(std::abs(sag / (-2.94 * std::sin(0.6) / 60) - 1) < 0.1, "MIT mode sags under gravity by g sin(q) / kp");
    CHECK(std::abs(t_imp.q[k0] - 0.6) < 2e-3 && std::abs(d_imp / (2.0 / 60) - 1) < 0.05,
          "impedance control renders K around q* with gravity compensated");
  }

  std::printf("compliance (admittance): Ma 0.05, Da 2, Ka 20 (critically damped, wn 20 rad/s); external 2 N m step\n");
  {
    Load::JointParams jp;
    jp.viscous = 0.05;
    jp.external_torque = [](double t) { return t > 0.2 ? 2.0 : 0.0; };
    CascadePositionController inner({60.0, 2.0, 40.0, 30.0});
    AdmittanceController adm({0.05, 2.0, 20.0}, inner);
    auto tr = bench(jp, foc).run(adm, [](double) { return JointCommand{}; }, 1.0);
    const std::size_t k = std::size_t(0.3 / (20 * kTau));
    const double wt = 20 * 0.1, expect = 0.1 * (1 - (1 + wt) * std::exp(-wt));
    std::printf("  at 0.1 s after the step: %.4f rad (virtual model %.4f); steady %.4f (tau / Ka = %.4f)\n", tr.q[k], expect,
                tail_mean(tr.q), 0.1);
    CHECK(std::abs(tail_mean(tr.q) - 0.1) < 0.003, "the joint yields to the external torque as the virtual spring");
    CHECK(std::abs(tr.q[k] / expect - 1) < 0.15, "and with the virtual dynamics (within 15 %% at 0.1 s)");
  }

  std::printf("force control: wall at 0.3 rad, start 0.2 rad in free space, 5 N m contact torque, gravity compensated\n");
  for (double kw : {500.0, 2000.0, 10000.0}) {
    Load::JointParams jp;
    jp.gravity_torque = 2.94; jp.viscous = 0.05; jp.q0 = 0.2;
    jp.wall = true; jp.q_wall = 0.3; jp.k_wall = kw; jp.d_wall = 2.0;
    ForceController fc({0.5, 20.0, 1.5, JointModel{2.94, 0.05, 0, 0}});
    auto cmd = [](double) { JointCommand c; c.tau_contact = 5.0; return c; };
    JointSensors js;
    js.torque_noise = 0.02;
    auto tr = bench(jp, foc, js).run(fc, cmd, 1.5);
    std::printf("  wall %6.0f N m/rad: contact torque %.3f N m (std %.3f) with the F/T sensor\n", kw, tail_mean(tr.tau_contact),
                tail_std(tr.tau_contact));
    CHECK(std::abs(tail_mean(tr.tau_contact) - 5.0) < 0.1 && tail_std(tr.tau_contact) < 0.1,
          "force control holds 5 N m against a %.0f N m/rad wall", kw);
    if (kw == 2000.0) {
      JointSensors est;
      est.torque_sensor = false;
      auto t2 = bench(jp, foc, est).run(fc, cmd, 1.5);
      std::printf("  without a sensor (estimate N kt i_q): contact %.3f N m; the estimate includes gravity %.3f N m\n",
                  tail_mean(t2.tau_contact), 2.94 * std::sin(0.3));
      CHECK(std::abs(tail_mean(t2.tau_contact) - (5.0 - 2.94 * std::sin(0.3))) < 0.15,
            "a current-based estimate is off by the gravity torque the motor also carries");
    }
  }
  std::printf("force control against a 10000 N m/rad wall: the limit of explicit force control\n");
  {
    Load::JointParams jp;
    jp.gravity_torque = 2.94; jp.viscous = 0.05; jp.q0 = 0.2;
    jp.wall = true; jp.q_wall = 0.3; jp.k_wall = 10000.0; jp.d_wall = 2.0;
    auto cmd = [](double) { JointCommand c; c.tau_contact = 5.0; return c; };
    ForceController weak({0.5, 20.0, 0.6, JointModel{2.94, 0.05, 0, 0}});
    auto t1 = bench(jp, foc, {}, 20).run(weak, cmd, 1.5);
    auto t4 = bench(jp, foc, {}, 5).run(weak, cmd, 1.5);
    std::printf("  kd 0.6 at 1 kHz: contact std %.2f N m; same gains at 4 kHz: std %.3f N m; kd 1.5 at 1 kHz: see above\n",
                tail_std(t1.tau_contact), tail_std(t4.tau_contact));
    CHECK(tail_std(t1.tau_contact) > 1.0, "too little damping at 1 kHz chatters against a stiff wall");
    CHECK(tail_std(t4.tau_contact) < 0.1, "a 4 kHz force loop with the same gains is stable");
  }
  return CHECK_DONE();
}
