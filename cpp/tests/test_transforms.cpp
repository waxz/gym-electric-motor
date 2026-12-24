#include <cmath>

#include "check.hpp"
#include "gem/transforms.hpp"

using namespace gem;

int main() {
  const Vec2 dq{1.3, -0.4};
  const double eps = 0.77;
  const Vec2 back = abc_to_dq(dq_to_abc(dq, eps), eps);
  CHECK(std::abs(back[0] - dq[0]) < 1e-14 && std::abs(back[1] - dq[1]) < 1e-14, "dq -> abc -> dq is the identity");
  const Vec3 abc = dq_to_abc(dq, eps);
  CHECK(std::abs(abc[0] + abc[1] + abc[2]) < 1e-14, "balanced phases sum to zero");
  const Vec3 cm{-0.5, -0.5, -0.5};
  const Vec2 z = abc_to_dq(cm, 1.0);
  CHECK(std::abs(z[0]) < 1e-15 && std::abs(z[1]) < 1e-15, "common mode has no dq component");
  // amplitude-invariant: a unit d-axis vector at eps = 0 is phase a = 1
  const Vec3 a = dq_to_abc({1, 0}, 0);
  CHECK(std::abs(a[0] - 1) < 1e-15 && std::abs(a[1] + 0.5) < 1e-15, "amplitude-invariant (GEM t_23 / t_32)");
  CHECK(std::abs(wrap_angle(3 * M_PI) - M_PI) < 1e-12 && std::abs(wrap_angle(-0.5) + 0.5) < 1e-15,
        "epsilon wrapping into (-pi, pi]");
  return CHECK_DONE();
}
