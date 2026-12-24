// Coordinate transforms with gym-electric-motor's conventions (amplitude-invariant Clarke, Park with the electrical
// angle): ThreePhaseMotor.t_23 / t_32 / q / q_inv.
#pragma once
#include <array>
#include <cmath>

namespace gem {

using Vec2 = std::array<double, 2>;
using Vec3 = std::array<double, 3>;

inline Vec2 abc_to_alphabeta(const Vec3& x) {
  return {2.0 / 3.0 * (x[0] - 0.5 * x[1] - 0.5 * x[2]), 2.0 / 3.0 * (0.5 * std::sqrt(3.0) * (x[1] - x[2]))};
}
inline Vec3 alphabeta_to_abc(const Vec2& x) {
  const double h = 0.5 * std::sqrt(3.0);
  return {x[0], -0.5 * x[0] + h * x[1], -0.5 * x[0] - h * x[1]};
}
// GEM q(): rotate a dq vector by +eps into alpha-beta.
inline Vec2 dq_to_alphabeta(const Vec2& dq, double eps) {
  const double c = std::cos(eps), s = std::sin(eps);
  return {c * dq[0] - s * dq[1], s * dq[0] + c * dq[1]};
}
inline Vec2 alphabeta_to_dq(const Vec2& ab, double eps) { return dq_to_alphabeta(ab, -eps); }
inline Vec2 abc_to_dq(const Vec3& abc, double eps) { return alphabeta_to_dq(abc_to_alphabeta(abc), eps); }
inline Vec3 dq_to_abc(const Vec2& dq, double eps) { return alphabeta_to_abc(dq_to_alphabeta(dq, eps)); }

// GEM's epsilon wrapping: x mod 2 pi, then into (-pi, pi].
inline double wrap_angle(double x) {
  double e = std::fmod(x, 2 * M_PI);
  if (e < 0) e += 2 * M_PI;
  if (e > M_PI) e -= 2 * M_PI;
  return e;
}

}  // namespace gem
