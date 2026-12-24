// C interface (for ctypes, firmware-in-the-loop harnesses, or other languages).
#include "gemcpp/pmsm.hpp"

extern "C" {
// m: p, Rs, Ld, Lq, psi, J; d: Vdc, Imax, f_pwm, bw, hold_abc, angle_comp, delay, substeps, d_priority;
// l: mode, a, b, c, j_load
void* gemcpp_create(int n, const double* m, const double* d, const double* l) {
  gemcpp::MotorParams mp{m[0], m[1], m[2], m[3], m[4], m[5]};
  gemcpp::DriveParams dp{d[0], d[1], d[2], d[3], int(d[4]), d[5], int(d[6]), int(d[7]), int(d[8])};
  gemcpp::LoadParams lp{int(l[0]), l[1], l[2], l[3], l[4]};
  return new gemcpp::Batch(n, mp, dp, lp);
}
void gemcpp_set_omega(void* b, const double* w) {
  auto* B = static_cast<gemcpp::Batch*>(b);
  std::copy(w, w + B->size(), B->omega());
}
// run `steps` control periods with constant references; write i_d, i_q of every step for motor 0..n-1 if out != 0
void gemcpp_run(void* b, const double* iq_ref, int steps, double* out_id, double* out_iq) {
  auto* B = static_cast<gemcpp::Batch*>(b);
  const std::size_t n = B->size();
  for (int s = 0; s < steps; ++s) {
    B->step(iq_ref);
    if (out_id) std::copy(B->i_d(), B->i_d() + n, out_id + std::size_t(s) * n);
    if (out_iq) std::copy(B->i_q(), B->i_q() + n, out_iq + std::size_t(s) * n);
  }
}
void gemcpp_get(void* b, double* id, double* iq, double* w, double* tau) {
  auto* B = static_cast<gemcpp::Batch*>(b);
  const std::size_t n = B->size();
  std::copy(B->i_d(), B->i_d() + n, id);
  std::copy(B->i_q(), B->i_q() + n, iq);
  std::copy(B->omega(), B->omega() + n, w);
  std::copy(B->torque(), B->torque() + n, tau);
}
void gemcpp_destroy(void* b) { delete static_cast<gemcpp::Batch*>(b); }
}
