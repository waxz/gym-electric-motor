// A reference FOC current controller: the algorithm of examples/foc_test_bench/foc_test_bench.py, in C++.
// PI per axis (Kp = L * bw, Ki = R * bw), speed-voltage decoupling, voltage limit u_dc/sqrt(3) with d-axis priority
// and conditional-integration anti-windup, inverse Park with an angle advance, SVPWM (min-max injection).
#pragma once
#include <algorithm>
#include <cmath>

#include "gem/controller.hpp"
#include "gem/motor.hpp"

namespace gem {

class FocPi : public CurrentController {
 public:
  struct Params {
    double bandwidth_hz = 1000;
    double tau = 50e-6;           // control period, s
    double angle_advance = 1.0;   // periods (1: GEM's one-step dead time with dq hold; ~1.5: a real inverter)
  };
  FocPi(const SynchronousMotor& m, Params p) : m_(m), p_(p) {}
  void reset() override { zd_ = zq_ = 0; }

  Duty update(const Measurement& meas, const CurrentReference& ref) override {
    const Vec2 i = abc_to_dq(meas.i_abc, meas.theta_e);
    const double we = m_.p * meas.omega_m, bw = 2 * M_PI * p_.bandwidth_hz;
    const double u_max = meas.u_dc / std::sqrt(3.0);
    const double ed = ref.i_d - i[0], eq = ref.i_q - i[1];
    double ud = m_.l_d * bw * ed + zd_ - we * m_.l_q * i[1];
    double uq = m_.l_q * bw * eq + zq_ + we * (m_.l_d * i[0] + m_.psi_p);
    const bool free = std::hypot(ud, uq) <= u_max;
    ud = std::clamp(ud, -u_max, u_max);
    const double lim = std::sqrt(std::max(u_max * u_max - ud * ud, 0.0));
    uq = std::clamp(uq, -lim, lim);
    if (free) {
      zd_ += m_.r_s * bw * p_.tau * ed;
      zq_ += m_.r_s * bw * p_.tau * eq;
    }
    Vec3 abc = dq_to_abc({ud, uq}, meas.theta_e + p_.angle_advance * we * p_.tau);
    const double mid = 0.5 * (*std::max_element(abc.begin(), abc.end()) + *std::min_element(abc.begin(), abc.end()));
    Duty d;
    for (int k = 0; k < 3; ++k) d[k] = std::clamp((abc[k] - mid) / (meas.u_dc / 2), -1.0, 1.0);
    return d;
  }

 private:
  SynchronousMotor m_;
  Params p_;
  double zd_ = 0, zq_ = 0;
};

}  // namespace gem
