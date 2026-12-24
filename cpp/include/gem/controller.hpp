// The firmware-facing side: what a current controller sees and returns. Implement CurrentController to test your
// own FOC code against the plant (see bench.hpp and examples/foc_bench.cpp).
#pragma once
#include "gem/transforms.hpp"

namespace gem {

struct Measurement {
  double t = 0;        // time of the sample, s
  Vec3 i_abc{};        // phase currents, A (after the sensor model)
  double theta_m = 0;  // mechanical rotor angle, rad (after the encoder model)
  double theta_e = 0;  // electrical angle = pole pairs * theta_m, rad
  double omega_m = 0;  // mechanical speed, rad/s
  double u_dc = 0;     // bus voltage, V
};

struct CurrentReference {
  double i_d = 0, i_q = 0;
};

// Duty cycles per leg in [-1, 1]: leg voltage = duty * u_dc / 2 (gym-electric-motor's Cont-B6C convention).
using Duty = Vec3;

class CurrentController {
 public:
  virtual ~CurrentController() = default;
  virtual void reset() {}
  // Called once per control period with the latest sample; the bench applies the result after the configured
  // computation delay (SystemConfig::dead_time_steps).
  virtual Duty update(const Measurement& m, const CurrentReference& ref) = 0;
};

}  // namespace gem
