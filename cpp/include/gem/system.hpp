// SynchronousMotorSystem: supply -> B6 bridge -> synchronous motor -> mechanical load, one control period (tau) per
// simulate() call, with gym-electric-motor's step semantics (SynchronousMotorSystem.simulate) and an optional
// DeadTimeProcessor (action applied `dead_time_steps` calls later).
//
// Voltage hold over a sub-interval:
//   GemDq: the dq voltage is computed with the angle at the start of the sub-interval and held (exactly GEM);
//   Abc:   the phase voltages are held and the dq voltage turns with the rotor, as with a real inverter.
//
// Reported state follows GEM: i_abc, u_abc and u_dq use the angle at the start of the last sub-interval; epsilon is
// the end angle wrapped into (-pi, pi]. Use i_abc_end() for currents in the end-of-step frame (what sensors see).
#pragma once
#include <cmath>
#include <deque>
#include <type_traits>
#include <vector>

#include "gem/converter.hpp"
#include "gem/load.hpp"
#include "gem/motor.hpp"
#include "gem/transforms.hpp"

namespace gem {

enum class VoltageHold { GemDq, Abc };

struct SystemConfig {
  double tau = 1e-4;            // control period, s
  double u_sup = 300;           // ideal DC supply, V (GEM IdealVoltageSupply u_nominal)
  int substeps = 20;            // RK4 steps per control period (GEM integrates with scipy's adaptive dopri5)
  int dead_time_steps = 0;      // GEM DeadTimeProcessor(steps)
  VoltageHold hold = VoltageHold::GemDq;
};

struct State {
  double t = 0, omega = 0, torque = 0;
  Vec3 i_abc{}, u_abc{};
  Vec2 i_dq{}, u_dq{};
  double epsilon = 0, u_sup = 0;
  double theta_m = 0;           // mechanical angle (not a GEM state; integrated for encoder models)
};

template <class Converter>
class SynchronousMotorSystem {
 public:
  using Action = std::conditional_t<std::is_same_v<Converter, FiniteB6Bridge>, int, Vec3>;

  SynchronousMotorSystem(SynchronousMotor motor, Converter conv, Load load, SystemConfig cfg)
      : m_(motor), conv_(conv), load_(std::move(load)), cfg_(cfg) {}

  const State& reset() {
    conv_.reset();
    x_ = {load_.initial_omega(), 0, 0, m_.p * load_.initial_theta(), load_.initial_theta()};
    t_ = 0;
    queue_.assign(cfg_.dead_time_steps, Action{});
    s_ = State{};
    s_.omega = x_[0];
    s_.u_sup = cfg_.u_sup;
    const Vec3 r = conv_.reset_output();
    for (int k = 0; k < 3; ++k) s_.u_abc[k] = r[k] * cfg_.u_sup;
    s_.u_dq = abc_to_dq(s_.u_abc, 0.0);
    s_.theta_m = x_[4];
    return s_;
  }

  const State& simulate(const Action& action) {
    Action active = action;
    if (cfg_.dead_time_steps > 0) {      // GEM: pop() the oldest from the right, appendleft() the new one
      active = queue_.back();
      queue_.pop_back();
      queue_.push_front(action);
    }
    double eps = x_[3];
    Vec3 i_in = dq_to_abc({x_[1], x_[2]}, eps);
    const std::vector<double> times = conv_.set_action(active, t_);
    double t0 = t_;
    Vec3 u_in{};
    Vec2 u_dq{};
    for (std::size_t k = 0; k + 1 < times.size(); ++k) {
      u_in = scaled(conv_.convert(i_in, times[k]));
      u_dq = abc_to_dq(u_in, eps);
      integrate(t0, times[k], u_in, u_dq);
      t0 = times[k];
      eps = x_[3];
      i_in = dq_to_abc({x_[1], x_[2]}, eps);
    }
    const double t_end = t_ + cfg_.tau;
    u_in = scaled(conv_.convert(i_in, t_end));
    u_dq = abc_to_dq(u_in, eps);
    integrate(t0, t_end, u_in, u_dq);
    t_ = t_end;
    const Vec2 i_dq{x_[1], x_[2]};
    s_.t = t_;
    s_.omega = x_[0];
    s_.torque = m_.torque(i_dq);
    s_.i_dq = i_dq;
    s_.i_abc = dq_to_abc(i_dq, eps);
    s_.u_abc = u_in;
    s_.u_dq = u_dq;
    s_.epsilon = wrap_angle(x_[3]);
    s_.u_sup = cfg_.u_sup;
    s_.theta_m = x_[4];
    return s_;
  }

  const State& state() const { return s_; }
  Vec3 i_abc_end() const { return dq_to_abc({x_[1], x_[2]}, x_[3]); }
  double epsilon_raw() const { return x_[3]; }
  const SynchronousMotor& motor() const { return m_; }
  const Load& load() const { return load_; }
  double theta_m_raw() const { return x_[4]; }
  double omega_raw() const { return x_[0]; }
  double time() const { return t_; }
  const SystemConfig& config() const { return cfg_; }

 private:
  using X = std::array<double, 5>;   // omega, i_sd, i_sq, epsilon, theta_m

  Vec3 scaled(const Vec3& u) const { return {u[0] * cfg_.u_sup, u[1] * cfg_.u_sup, u[2] * cfg_.u_sup}; }

  X f(double t, const X& x, const Vec3& u_in, const Vec2& u_dq) const {
    const Vec2 i{x[1], x[2]};
    const Vec2 u = cfg_.hold == VoltageHold::Abc ? abc_to_dq(u_in, x[3]) : u_dq;
    const Vec2 di = m_.di_dt(i, u, x[0]);
    return {load_.domega_dt(t, x[0], m_.torque(i), m_.j_rotor, x[4]), di[0], di[1], m_.p * x[0], x[0]};
  }

  void integrate(double t0, double t1, const Vec3& u_in, const Vec2& u_dq) {
    if (t1 <= t0) return;
    const int n = std::max(1, int(std::ceil(cfg_.substeps * (t1 - t0) / cfg_.tau - 1e-9)));
    const double h = (t1 - t0) / n;
    for (int s = 0; s < n; ++s) {
      const double t = t0 + s * h;
      const X k1 = f(t, x_, u_in, u_dq);
      const X k2 = f(t + h / 2, add(x_, k1, h / 2), u_in, u_dq);
      const X k3 = f(t + h / 2, add(x_, k2, h / 2), u_in, u_dq);
      const X k4 = f(t + h, add(x_, k3, h), u_in, u_dq);
      for (int j = 0; j < 5; ++j) x_[j] += h / 6 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]);
    }
  }
  static X add(const X& x, const X& k, double h) {
    X y;
    for (int j = 0; j < 5; ++j) y[j] = x[j] + h * k[j];
    return y;
  }

  SynchronousMotor m_;
  Converter conv_;
  Load load_;
  SystemConfig cfg_;
  X x_{};
  double t_ = 0;
  std::deque<Action> queue_;
  State s_{};
};

using ContPMSMSystem = SynchronousMotorSystem<ContB6Bridge>;
using FinitePMSMSystem = SynchronousMotorSystem<FiniteB6Bridge>;

}  // namespace gem
