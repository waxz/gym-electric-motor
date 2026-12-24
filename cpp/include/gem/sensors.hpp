// Sensor models between plant and controller: encoder resolution and delay, current sampling delay, offset, noise and
// quantization.
//
// Delays are in control periods (one sample per Bench step). The encoder delay applies to the angle and to the speed
// derived from it; the current delay to the phase currents. At steady speed the controller then sees its dq currents
// rotated by we * (encoder_delay - current_delay) * tau: an encoder that is late makes the true current vector lag the
// q axis, a current sample that is late makes it lead, and equal delays cancel in steady state (they do not cancel in
// transients). Measured on a T-motor U8Lite KV100 drive: a net lag of 0.39 ms (motor-cookbook chapter 23).
#pragma once
#include <cmath>
#include <deque>
#include <random>

#include "gem/controller.hpp"
#include "gem/system.hpp"

namespace gem {

struct SensorModel {
  int encoder_bits = 0;          // 0: ideal angle; else counts per mechanical turn = 2^bits
  double current_lsb = 0;        // A per count; 0: no quantization
  double current_noise = 0;      // A, standard deviation
  Vec3 current_offset{0, 0, 0};  // A
  int encoder_delay_steps = 0;   // control periods by which the angle (and speed) reach the controller late
  int current_delay_steps = 0;   // control periods by which the phase currents reach the controller late
  unsigned seed = 1;

  template <class System>
  Measurement sample(const System& sys) {
    const State& s = sys.state();
    Measurement m;
    m.t = s.t;
    m.u_dc = s.u_sup;
    hist_.push_back({s.theta_m, s.omega, sys.i_abc_end()});
    const std::size_t keep = std::size_t(std::max(encoder_delay_steps, current_delay_steps)) + 1;
    while (hist_.size() > keep) hist_.pop_front();
    const Sample& enc = hist_[hist_.size() - 1 - std::min<std::size_t>(encoder_delay_steps, hist_.size() - 1)];
    const Sample& cur = hist_[hist_.size() - 1 - std::min<std::size_t>(current_delay_steps, hist_.size() - 1)];
    m.omega_m = enc.omega;
    double th = enc.theta_m;
    if (encoder_bits > 0) {
      const double d = 2 * M_PI / std::pow(2.0, encoder_bits);
      th = std::floor(th / d) * d;
    }
    m.theta_m = th;
    m.theta_e = wrap_angle(sys.motor().p * th);
    const Vec3& i = cur.i_abc;
    for (int k = 0; k < 3; ++k) {
      double v = i[k] + current_offset[k];
      if (current_noise > 0) v += current_noise * normal_(rng_);
      if (current_lsb > 0) v = std::round(v / current_lsb) * current_lsb;
      m.i_abc[k] = v;
    }
    return m;
  }
  void reset() {
    rng_.seed(seed);
    hist_.clear();
  }

 private:
  struct Sample {
    double theta_m, omega;
    Vec3 i_abc;
  };
  std::deque<Sample> hist_;
  std::mt19937 rng_{1};
  std::normal_distribution<double> normal_{0.0, 1.0};
};

}  // namespace gem
