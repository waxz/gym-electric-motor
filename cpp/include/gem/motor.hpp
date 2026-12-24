// Synchronous motors in the rotor (dq) frame: gym-electric-motor's PermanentMagnetSynchronousMotor, and
// SynchronousReluctanceMotor as the case psi_p = 0 (the same equations with no magnet flux).
#pragma once
#include "gem/transforms.hpp"

namespace gem {

struct SynchronousMotor {
  // GEM motor_parameter names. Defaults: GEM 3.0.3's PermanentMagnetSynchronousMotor.
  double p = 3, r_s = 18e-3, l_d = 0.37e-3, l_q = 1.2e-3, psi_p = 66e-3, j_rotor = 0.03883;

  static SynchronousMotor gem_default_pmsm() { return {}; }
  static SynchronousMotor gem_default_synrm() { return {4, 0.57, 10.1e-3, 4.1e-3, 0.0, 0.8e-3}; }

  // d/dt [i_sd, i_sq] for dq voltage u and mechanical speed omega (GEM electrical_ode; d eps/dt = p omega).
  Vec2 di_dt(const Vec2& i, const Vec2& u, double omega) const {
    const double we = p * omega;
    return {(u[0] - r_s * i[0] + we * l_q * i[1]) / l_d, (u[1] - r_s * i[1] - we * (l_d * i[0] + psi_p)) / l_q};
  }
  double torque(const Vec2& i) const { return 1.5 * p * (psi_p + (l_d - l_q) * i[0]) * i[1]; }
};

}  // namespace gem
