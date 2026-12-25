// Synchronous motors in the rotor (dq) frame: gym-electric-motor's PermanentMagnetSynchronousMotor, and
// SynchronousReluctanceMotor as the case psi_p = 0 (the same equations with no magnet flux).
#pragma once
#include <algorithm>
#include <cmath>

#include "gem/transforms.hpp"

namespace gem {

struct SynchronousMotor {
  // GEM motor_parameter names. Defaults: GEM 3.0.3's PermanentMagnetSynchronousMotor.
  double p = 3, r_s = 18e-3, l_d = 0.37e-3, l_q = 1.2e-3, psi_p = 66e-3, j_rotor = 0.03883;
  // Not in GEM: torque-constant saturation, torque x max(0, 1 - kt_sat |i|) with |i| the current amplitude in A
  // (motor-cookbook chapter 23; fitted by gem/identify.hpp). 0 (default) is GEM's linear motor. The electrical
  // equations are unchanged: the back-EMF keeps psi_p, as measured at low current.
  double kt_sat = 0.0;

  static SynchronousMotor gem_default_pmsm() { return {}; }
  static SynchronousMotor gem_default_synrm() { return {4, 0.57, 10.1e-3, 4.1e-3, 0.0, 0.8e-3}; }

  // d/dt [i_sd, i_sq] for dq voltage u and mechanical speed omega (GEM electrical_ode; d eps/dt = p omega).
  Vec2 di_dt(const Vec2& i, const Vec2& u, double omega) const {
    const double we = p * omega;
    return {(u[0] - r_s * i[0] + we * l_q * i[1]) / l_d, (u[1] - r_s * i[1] - we * (l_d * i[0] + psi_p)) / l_q};
  }
  double torque(const Vec2& i) const {
    const double t = 1.5 * p * (psi_p + (l_d - l_q) * i[0]) * i[1];
    return kt_sat > 0 ? t * std::max(0.0, 1.0 - kt_sat * std::hypot(i[0], i[1])) : t;
  }
};

}  // namespace gem
