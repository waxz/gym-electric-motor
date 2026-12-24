// Sensor models between plant and controller: encoder resolution, current offset, noise and quantization.
#pragma once
#include <cmath>
#include <random>

#include "gem/controller.hpp"
#include "gem/system.hpp"

namespace gem {

struct SensorModel {
  int encoder_bits = 0;          // 0: ideal angle; else counts per mechanical turn = 2^bits
  double current_lsb = 0;        // A per count; 0: no quantization
  double current_noise = 0;      // A, standard deviation
  Vec3 current_offset{0, 0, 0};  // A
  unsigned seed = 1;

  template <class System>
  Measurement sample(const System& sys) {
    const State& s = sys.state();
    Measurement m;
    m.t = s.t;
    m.u_dc = s.u_sup;
    m.omega_m = s.omega;
    double th = s.theta_m;
    if (encoder_bits > 0) {
      const double d = 2 * M_PI / std::pow(2.0, encoder_bits);
      th = std::floor(th / d) * d;
    }
    m.theta_m = th;
    m.theta_e = wrap_angle(sys.motor().p * th);
    const Vec3 i = sys.i_abc_end();
    for (int k = 0; k < 3; ++k) {
      double v = i[k] + current_offset[k];
      if (current_noise > 0) v += current_noise * normal_(rng_);
      if (current_lsb > 0) v = std::round(v / current_lsb) * current_lsb;
      m.i_abc[k] = v;
    }
    return m;
  }
  void reset() { rng_.seed(seed); }

 private:
  std::mt19937 rng_{1};
  std::normal_distribution<double> normal_{0.0, 1.0};
};

}  // namespace gem
