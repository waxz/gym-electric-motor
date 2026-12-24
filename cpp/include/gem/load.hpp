// Mechanical loads with gym-electric-motor's equations.
#pragma once
#include <cmath>
#include <functional>

namespace gem {

struct Load {
  enum class Type { ConstantSpeed, PolynomialStatic, ExternalSpeed } type = Type::ConstantSpeed;
  double omega_fixed = 0;                          // ConstantSpeed
  double a = 0, b = 0, c = 0, j_load = 0;          // PolynomialStatic: T_L = sign c w^2 + b w + a (linear near 0)
  double tau_decay = 1e-3;                         // PolynomialStatic: GEM's smoothing of the constant term
  std::function<double(double)> speed_profile;     // ExternalSpeed: omega(t)
  double profile_tau = 1e-4;                       // ExternalSpeed: GEM's forward-Euler horizon (its own tau)

  static Load constant_speed(double w) { Load l; l.omega_fixed = w; return l; }
  static Load polynomial(double a, double b, double c, double j_load) {
    Load l; l.type = Type::PolynomialStatic; l.a = a; l.b = b; l.c = c; l.j_load = j_load; return l;
  }
  static Load external(std::function<double(double)> profile, double tau) {
    Load l; l.type = Type::ExternalSpeed; l.speed_profile = std::move(profile); l.profile_tau = tau; return l;
  }

  double initial_omega() const {
    if (type == Type::ConstantSpeed) return omega_fixed;
    if (type == Type::ExternalSpeed) return speed_profile(0.0);
    return 0.0;
  }
  // d omega / dt at time t for motor torque T (j_rotor: the motor's rotor inertia)
  double domega_dt(double t, double omega, double T, double j_rotor) const {
    switch (type) {
      case Type::ConstantSpeed: return 0.0;
      case Type::ExternalSpeed: return (speed_profile(t + profile_tau) - omega) / profile_tau;
      case Type::PolynomialStatic: {
        const double J = j_load + j_rotor;
        const double sign = (omega > 0) - (omega < 0);
        const double w_lim = a / J * tau_decay;
        const double a_eff = std::abs(omega) > w_lim ? sign * a : J / tau_decay * omega;
        const double TL = sign * c * omega * omega + b * omega + a_eff;
        return (T - TL) / J;
      }
    }
    return 0.0;
  }
};

}  // namespace gem
