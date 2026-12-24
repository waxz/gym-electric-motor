// Mechanical loads: gym-electric-motor's (constant speed, polynomial static, external speed) and a robot joint behind a
// gear (link inertia, gravity, friction, a unilateral wall, an external torque) for joint-control tests.
#pragma once
#include <algorithm>
#include <cmath>
#include <functional>

namespace gem {

struct Load {
  enum class Type { ConstantSpeed, PolynomialStatic, ExternalSpeed, Joint } type = Type::ConstantSpeed;
  double omega_fixed = 0;                          // ConstantSpeed
  double a = 0, b = 0, c = 0, j_load = 0;          // PolynomialStatic: T_L = sign c w^2 + b w + a (linear near 0)
  double tau_decay = 1e-3;                         // PolynomialStatic: GEM's smoothing of the constant term
  std::function<double(double)> speed_profile;     // ExternalSpeed: omega(t)
  double profile_tau = 1e-4;                       // ExternalSpeed: GEM's forward-Euler horizon (its own tau)

  // Joint (all joint-side quantities; q = motor angle / gear_ratio)
  struct JointParams {
    double gear_ratio = 9.0;
    double link_inertia = 0.02;     // kg m^2 about the joint
    double gravity_torque = 0.0;    // m g l: gravity torque = gravity_torque * sin(q)
    double viscous = 0.0;           // N m s/rad
    double coulomb = 0.0;           // N m (smooth sign, 0.01 rad/s)
    double q0 = 0.0;                // initial joint angle, rad
    bool wall = false;              // unilateral contact for q > q_wall
    double q_wall = 0.5, k_wall = 2000.0, d_wall = 5.0;   // rad, N m/rad, N m s/rad
    std::function<double(double)> external_torque;      // torque applied to the joint by the world, N m (t)
  } joint;

  static Load constant_speed(double w) { Load l; l.omega_fixed = w; return l; }
  static Load polynomial(double a, double b, double c, double j_load) {
    Load l; l.type = Type::PolynomialStatic; l.a = a; l.b = b; l.c = c; l.j_load = j_load; return l;
  }
  static Load external(std::function<double(double)> profile, double tau) {
    Load l; l.type = Type::ExternalSpeed; l.speed_profile = std::move(profile); l.profile_tau = tau; return l;
  }

  static Load robot_joint(const JointParams& jp) {
    Load l; l.type = Type::Joint; l.joint = jp; return l;
  }
  // Joint: contact torque the robot exerts on the wall (>= 0), from joint angle and speed
  double contact_torque(double q, double dq) const {
    if (type != Type::Joint || !joint.wall || q <= joint.q_wall) return 0.0;
    return std::max(0.0, joint.k_wall * (q - joint.q_wall) + joint.d_wall * dq);
  }
  double external_torque(double t) const {
    return (type == Type::Joint && joint.external_torque) ? joint.external_torque(t) : 0.0;
  }
  double initial_theta() const { return type == Type::Joint ? joint.q0 * joint.gear_ratio : 0.0; }
  double initial_omega() const {
    if (type == Type::ConstantSpeed) return omega_fixed;
    if (type == Type::ExternalSpeed) return speed_profile(0.0);
    return 0.0;
  }
  // d omega / dt at time t for motor torque T (j_rotor: the motor's rotor inertia; theta: motor angle, used by Joint)
  double domega_dt(double t, double omega, double T, double j_rotor, double theta = 0.0) const {
    switch (type) {
      case Type::ConstantSpeed: return 0.0;
      case Type::ExternalSpeed: return (speed_profile(t + profile_tau) - omega) / profile_tau;
      case Type::Joint: {
        const double N = joint.gear_ratio, q = theta / N, dq = omega / N;
        const double tau_j = joint.gravity_torque * std::sin(q) + joint.viscous * dq +
                             joint.coulomb * std::tanh(dq / 0.01) + contact_torque(q, dq) - external_torque(t);
        return (T - tau_j / N) / (j_rotor + joint.link_inertia / (N * N));
      }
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
