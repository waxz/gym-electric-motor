// Timing: one motor, and a batch the size of 4096 robots x 12 joints.
#include <chrono>
#include <cstdio>
#include <vector>

#include "gemcpp/pmsm.hpp"

int main() {
  gemcpp::MotorParams m{14, 0.17, 6e-5, 6e-5, 0.1 / 21, 1e-4};
  gemcpp::DriveParams d;
  gemcpp::LoadParams l;
  for (std::size_t n : {std::size_t(1), std::size_t(49152)}) {
    gemcpp::Batch B(n, m, d, l);
    std::fill(B.omega(), B.omega() + n, 300.0);
    std::vector<double> ref(n, 20.0);
    const int steps = n == 1 ? 2000000 : 200;
    auto t0 = std::chrono::steady_clock::now();
    for (int s = 0; s < steps; ++s) B.step(ref.data());
    double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("n=%zu: %.3f us per control period (all motors), %.1f ns per motor-step; i_q[0]=%.4f\n", n,
                sec / steps * 1e6, sec / steps / n * 1e9, B.i_q()[0]);
  }
}
