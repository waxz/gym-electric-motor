// Three-phase B6 bridges with gym-electric-motor's conventions. Leg outputs are normalized: u_leg / u_sup in
// [-0.5, 0.5]. Contract (as GEM's converters): set_action(action, t) returns the switching times of the step (the last
// one is t + tau); convert(i_abc, t) returns the output of the sub-interval that ENDS at t.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "gem/transforms.hpp"

namespace gem {

// Cont-B6C: duty-cycle actions in [-1, 1] per leg, averaged over the step; interlocking time as a voltage discount
// sign(i) * t_il / tau per leg (GEM ContDynamicallyAveragedConverter / ContTwoQuadrantConverter).
class ContB6Bridge {
 public:
  ContB6Bridge(double tau, double interlocking_time = 0) : tau_(tau), t_il_(interlocking_time) {}
  void reset() { a_ = {0, 0, 0}; }
  Vec3 reset_output() const { return {-0.5, -0.5, -0.5}; }   // GEM: sub-converter reset 0 -> -0.5 per leg
  std::vector<double> set_action(const Vec3& action, double t) {
    for (int k = 0; k < 3; ++k) a_[k] = std::clamp(action[k], -1.0, 1.0);
    return {t + tau_};
  }
  Vec3 convert(const Vec3& i_abc, double /*t*/) const {
    Vec3 u{};
    for (int k = 0; k < 3; ++k) {
      const double d = 0.5 * (a_[k] + 1.0);
      const double sgn = (i_abc[k] > 0) - (i_abc[k] < 0);
      u[k] = std::clamp(d - sgn * t_il_ / tau_, 0.0, 1.0) - 0.5;
    }
    return u;
  }

 private:
  double tau_, t_il_;
  Vec3 a_{0, 0, 0};
};

// Finite-B6C: 8 switching states; per leg 1 = upper transistor on, 2 = lower on, 0 = both off (interlocking).
// GEM FiniteB6BridgeConverter / FiniteTwoQuadrantConverter.
class FiniteB6Bridge {
 public:
  FiniteB6Bridge(double tau, double interlocking_time = 0) : tau_(tau), t_il_(interlocking_time) {}
  void reset() {
    for (auto& l : legs_) l = Leg{};
  }
  Vec3 reset_output() const { return {-0.5, -0.5, -0.5}; }
  std::vector<double> set_action(int action, double t) {
    static const int sub[8][3] = {{2, 2, 2}, {2, 2, 1}, {2, 1, 2}, {2, 1, 1}, {1, 2, 2}, {1, 2, 1}, {1, 1, 2}, {1, 1, 1}};
    std::vector<double> times;
    for (int k = 0; k < 3; ++k) {
      Leg& L = legs_[k];
      const int a = sub[action][k];
      L.start = t;
      if (a == 0 || L.state == 0 || a == L.state || t_il_ == 0) {
        L.pattern = {a, a};
        times.push_back(t + tau_);
      } else {
        L.pattern = {0, a};
        times.push_back(t + t_il_);
        times.push_back(t + tau_);
      }
    }
    std::sort(times.begin(), times.end());
    times.erase(std::unique(times.begin(), times.end()), times.end());
    return times;
  }
  Vec3 convert(const Vec3& i_abc, double t) {
    Vec3 u{};
    for (int k = 0; k < 3; ++k) {
      Leg& L = legs_[k];
      L.state = (t - tau_ / 1000 > L.start + t_il_) ? L.pattern[1] : L.pattern[0];
      const double out = L.state == 1 ? 1.0 : L.state == 2 ? 0.0 : (i_abc[k] < 0 ? 1.0 : 0.0);
      u[k] = out - 0.5;
    }
    return u;
  }

 private:
  struct Leg {
    int state = 0;
    std::array<int, 2> pattern{0, 0};
    double start = 0;
  };
  double tau_, t_il_;
  std::array<Leg, 3> legs_{};
};

}  // namespace gem
