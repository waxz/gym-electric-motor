// Closed-loop tests of the reference FOC (gem::FocPi) on the C++ plant: the kind of tests to run on your own FOC.
#include <algorithm>
#include <cmath>

#include "check.hpp"
#include "gem/bench.hpp"
#include "gem/foc_pi.hpp"

using namespace gem;

static const SynchronousMotor kMotor{14, 0.17, 6e-5, 6e-5, 0.1 / 21, 1e-4};   // 48 V robot-joint motor (example)
static constexpr double kTau = 50e-6, kUdc = 48.0;

static ContPMSMSystem bench_system(double omega, VoltageHold hold = VoltageHold::GemDq) {
  SystemConfig c;
  c.tau = kTau;
  c.u_sup = kUdc;
  c.dead_time_steps = 1;
  c.hold = hold;
  return ContPMSMSystem(kMotor, ContB6Bridge(kTau), Load::constant_speed(omega), c);
}

struct StepResult { double rise, overshoot, id_peak, iq_end; };

static StepResult step(double omega, double iq, VoltageHold hold = VoltageHold::GemDq, double advance = 1.0,
                       int settle = 200, int steps = 60) {
  Bench b(bench_system(omega, hold));
  FocPi foc(kMotor, {1000.0, kTau, advance});
  auto tr = b.run(foc, [&](double t) { return CurrentReference{0, t >= settle * kTau - 1e-12 ? iq : 0}; }, settle + steps);
  StepResult r{1e9, 0, 0, tr.i_q.back()};
  for (int k = settle; k < settle + steps; ++k) {
    if (tr.i_q[k] >= 0.9 * iq && r.rise > 1e8) r.rise = (k - settle + 1) * kTau;
    r.overshoot = std::max(r.overshoot, tr.i_q[k] / iq - 1);
    r.id_peak = std::max(r.id_peak, std::abs(tr.i_d[k]));
  }
  return r;
}

int main() {
  std::printf("current step to 20 A, step = PWM period = 50 us, one-period computation delay\n");
  for (double w : {0.0, 300.0}) {
    const auto r = step(w, 20.0);
    std::printf("  %5.0f rad/s: rise %.2f ms, overshoot %.1f %%, peak |i_d| %.2f A\n", w, r.rise * 1e3,
                r.overshoot * 100, r.id_peak);
    CHECK(std::abs(r.iq_end - 20.0) < 0.1, "%.0f rad/s: settles to the reference", w);
    CHECK(r.overshoot < 0.10, "%.0f rad/s: overshoot below 10 %%", w);
    CHECK(r.rise < 3 / (2 * M_PI * 1000.0), "%.0f rad/s: rise within 3 / bandwidth", w);
  }

  std::printf("voltage-limited torque for i_q* = 40 A (theory: steady state with i_d = 0, |u| = u_dc/sqrt(3))\n");
  for (double w : {300.0, 360.0, 400.0}) {
    const auto r = step(w, 40.0, VoltageHold::GemDq, 1.0, 100, 400);
    const double we = kMotor.p * w, um = kUdc / std::sqrt(3.0);
    const double a = std::pow(we * kMotor.l_q, 2) + kMotor.r_s * kMotor.r_s, b = kMotor.r_s * we * kMotor.psi_p;
    const double c = std::pow(we * kMotor.psi_p, 2) - um * um;
    const double iq_lim = std::min(40.0, (-b + std::sqrt(std::max(b * b - a * c, 0.0))) / a);
    const double kt = 1.5 * kMotor.p * kMotor.psi_p;
    std::printf("  %5.0f rad/s: %.2f N m (theory %.2f)\n", w, kt * r.iq_end, kt * iq_lim);
    CHECK(std::abs(kt * (r.iq_end - iq_lim)) < 0.05, "%.0f rad/s: torque matches the voltage-limit theory", w);
  }

  std::printf("a real inverter (phase voltages held) at 300 rad/s: the angle advance must be about 1.5 periods\n");
  const auto ideal = step(300.0, 20.0);
  const auto a15 = step(300.0, 20.0, VoltageHold::Abc, 1.5);
  const auto a10 = step(300.0, 20.0, VoltageHold::Abc, 1.0);
  const auto a00 = step(300.0, 20.0, VoltageHold::Abc, 0.0);
  std::printf("  peak |i_d|: dq hold %.2f, abc hold with advance 1.5 / 1.0 / 0: %.2f / %.2f / %.2f A\n", ideal.id_peak,
              a15.id_peak, a10.id_peak, a00.id_peak);
  CHECK(std::abs(a15.id_peak - ideal.id_peak) < 0.5, "advance 1.5 on a real inverter behaves like the ideal plant");
  CHECK(a00.id_peak > a10.id_peak && a10.id_peak > a15.id_peak, "less advance -> more cross-coupling");

  std::printf("sensor model: 14-bit encoder, 0.2 A current offset on phase a\n");
  {
    SensorModel s;
    s.encoder_bits = 14;
    s.current_offset = {0.2, 0, 0};
    Bench b(bench_system(300.0), s);
    FocPi foc(kMotor, {1000.0, kTau, 1.0});
    auto tr = b.run(foc, [](double) { return CurrentReference{0, 10.0}; }, 2000);
    double lo = 1e9, hi = -1e9;
    for (int k = 1000; k < 2000; ++k) { lo = std::min(lo, tr.torque[k]); hi = std::max(hi, tr.torque[k]); }
    std::printf("  torque ripple %.3f N m peak-to-peak (an offset gives ripple at the electrical frequency)\n", hi - lo);
    CHECK(hi - lo > 0.01 && hi - lo < 0.2, "the offset shows up as a small torque ripple");
  }
  std::printf("sensor delays (50 kHz control): the true current angle from the q axis at 1000 rpm, i_q* = 10 A\n");
  {
    // the U8Lite KV100 measured in motor-cookbook chapter 23: 21 pole pairs, 2.31 mWb, 24 V, 0.39 ms net angle lag
    const SynchronousMotor u8{21, 0.093, 69e-6, 69e-6, 2.31e-3, 1e-4};
    const double tau = 20e-6, w = 1000 * 2 * M_PI / 60, we = u8.p * w;
    auto run_at = [&](int enc_steps, int cur_steps, double bw_hz) {
      SystemConfig c;
      c.tau = tau; c.u_sup = 24; c.dead_time_steps = 1; c.hold = VoltageHold::Abc;
      SensorModel s;
      s.encoder_delay_steps = enc_steps;
      s.current_delay_steps = cur_steps;
      Bench b(ContPMSMSystem(u8, ContB6Bridge(tau), Load::constant_speed(w), c), s);
      FocPi foc(u8, {bw_hz, tau, 1.5});
      return b.run(foc, [](double) { return CurrentReference{0, 10.0}; }, 5000);
    };
    auto angle = [](const Trace& tr) { return std::atan2(-tr.i_d.back(), tr.i_q.back()) * 180 / M_PI; };
    const double e20 = -we * 20 * tau * 180 / M_PI, e5 = -we * 5 * tau * 180 / M_PI;
    const double a0 = angle(run_at(0, 0, 3000)), ae = angle(run_at(20, 0, 3000));
    std::printf("  3 kHz loop: no delay %.1f deg; encoder 0.4 ms %.1f deg (-we tau = %.1f)\n", a0, ae, e20);
    CHECK(std::abs(a0) < 1.0, "no sensor delay: the current stays on the q axis");
    CHECK(std::abs(ae - e20) < 2.0, "a late encoder makes the current lag by we * delay (and the loop stays stable)");
    const double ai = angle(run_at(0, 5, 500)), ab = angle(run_at(5, 5, 500)), ae5 = angle(run_at(5, 0, 500));
    std::printf("  500 Hz loop, 0.1 ms: encoder %.1f, current %.1f, both %.1f deg (we tau = %.1f)\n", ae5, ai, ab, -e5);
    CHECK(std::abs(ae5 - e5) < 2.0 && std::abs(ai + e5) < 2.0, "late encoder: lag; late current sample: lead");
    CHECK(std::abs(ab) < 1.0, "equal encoder and current delays cancel in steady state");
    auto unstable = run_at(0, 20, 3000);
    double spread = 0;
    for (std::size_t k = 4000; k < 5000; ++k) spread = std::max(spread, std::abs(std::hypot(unstable.i_d[k], unstable.i_q[k]) - 10.0));
    std::printf("  3 kHz loop with the current sample 0.4 ms late: |i| deviates by up to %.1f A from 10 A\n", spread);
    CHECK(spread > 2.0, "a 0.4 ms current-sample delay destabilizes a 3 kHz current loop (so such a lag is not there)");
  }
  return CHECK_DONE();
}
