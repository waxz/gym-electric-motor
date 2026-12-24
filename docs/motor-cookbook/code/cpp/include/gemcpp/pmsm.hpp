// gemcpp: the core of gym-electric-motor's PMSM simulation in C++ (header-only, no dependencies).
// One control period per step, as GEM's env.step: controller -> (delay) -> averaged B6 inverter -> dq motor ->
// load. Batched structure-of-arrays over many motors; the step loop allocates nothing.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace gemcpp {

struct MotorParams {      // GEM PermanentMagnetSynchronousMotor: p, r_s, l_d, l_q, psi_p, j_rotor
  double p = 3, Rs = 18e-3, Ld = 0.37e-3, Lq = 1.2e-3, psi = 66e-3, J = 0.03883;
  double kt() const { return 1.5 * p * psi; }
};

struct DriveParams {
  double Vdc = 48, Imax = 40, f_pwm = 20e3, bw = 2 * M_PI * 1000;
  int hold_abc = 0;        // 0: dq voltage held over a period (GEM); 1: phase voltages held (real inverter)
  double angle_comp = 1;   // inverse-Park angle advance in periods (1 = exact for GEM's one-step dead time)
  int delay = 1;           // computation delay in periods (GEM DeadTimeProcessor steps); 0 or 1
  int substeps = 1;        // RK4 substeps per period
  int d_priority = 1;      // voltage limit: d-axis priority (1) or vector scaling (0)
  double Vmax() const { return Vdc / std::sqrt(3.0); }
};

struct LoadParams {        // mechanical: 0 = constant speed (GEM ConstantSpeedLoad); 1 = polynomial static load
  int mode = 0;
  double a = 0, b = 0, c = 0, j_load = 0;   // tau_L = a sign(w) + b w + c w^2 sign(w) (GEM PolynomialStaticLoad)
};

class Batch {
 public:
  Batch(std::size_t n, MotorParams m, DriveParams d, LoadParams l)
      : n_(n), m_(m), d_(d), l_(l), id_(n, 0), iq_(n, 0), zd_(n, 0), zq_(n, 0), vd_(n, 0), vq_(n, 0),
        w_(n, 0), th_(n, 0), tau_(n, 0) {}

  std::size_t size() const { return n_; }
  double* omega() { return w_.data(); }        // mechanical speed, rad/s (set for constant-speed loads)
  const double* i_d() const { return id_.data(); }
  const double* i_q() const { return iq_.data(); }
  const double* theta_e() const { return th_.data(); }
  const double* torque() const { return tau_.data(); }

  // Advance every motor by one control period with current references iq_ref[k] (i_d* = 0).
  void step(const double* iq_ref) {
    const double Ts = 1.0 / d_.f_pwm, h = Ts / d_.substeps;
    if (n_ < 4096) {                              // an OpenMP region costs ~0.5 us even with if(false)
      for (std::size_t k = 0; k < n_; ++k) step_one(k, iq_ref[k], Ts, h);
      return;
    }
#pragma omp parallel for schedule(static)
    for (std::size_t k = 0; k < n_; ++k) step_one(k, iq_ref[k], Ts, h);
  }

 private:
  void deriv(double i_d, double i_q, double u_d, double u_q, double we, double& did, double& diq) const {
    did = (u_d - m_.Rs * i_d + we * m_.Lq * i_q) / m_.Ld;
    diq = (u_q - m_.Rs * i_q - we * (m_.Ld * i_d + m_.psi)) / m_.Lq;
  }
  static void rot(double a, double b, double phi, double& x, double& y) {
    const double c = std::cos(phi), s = std::sin(phi);
    x = a * c - b * s;
    y = a * s + b * c;
  }

  void step_one(std::size_t k, double iqr, double Ts, double h) {
    const double we = m_.p * w_[k], Vmax = d_.Vmax();
    // --- controller (the code under test): PI + decoupling + voltage limit + anti-windup
    double ed = -id_[k], eq = std::clamp(iqr, -d_.Imax, d_.Imax) - iq_[k];
    double ud = m_.Ld * d_.bw * ed + zd_[k] - we * m_.Lq * iq_[k];
    double uq = m_.Lq * d_.bw * eq + zq_[k] + we * (m_.Ld * id_[k] + m_.psi);
    const bool free = std::hypot(ud, uq) <= Vmax;
    if (d_.d_priority) {
      ud = std::clamp(ud, -Vmax, Vmax);
      const double lim = std::sqrt(std::max(Vmax * Vmax - ud * ud, 0.0));
      uq = std::clamp(uq, -lim, lim);
    } else if (!free) {
      const double s = Vmax / std::hypot(ud, uq);
      ud *= s; uq *= s;
    }
    if (free) { zd_[k] += m_.Rs * d_.bw * Ts * ed; zq_[k] += m_.Rs * d_.bw * Ts * eq; }
    // --- computation delay: apply what was computed `delay` periods ago
    double ad = ud, aq = uq;
    if (d_.delay) { ad = vd_[k]; aq = vq_[k]; vd_[k] = ud; vq_[k] = uq; }
    const double phi0 = (d_.angle_comp - d_.delay) * we * Ts;
    // --- plant: RK4 over the period, speed frozen within a substep
    double i_d = id_[k], i_q = iq_[k], tsum = 0;
    double u0[2];
    rot(ad, aq, phi0, u0[0], u0[1]);              // dq hold: one rotation per period
    for (int s = 0; s < d_.substeps; ++s) {
      double u[3][2];
      for (int j = 0; j < 3; ++j) {
        if (d_.hold_abc) {
          rot(ad, aq, phi0 - we * (s + 0.5 * j) * h, u[j][0], u[j][1]);   // start, middle, end of the substep
        } else {
          u[j][0] = u0[0]; u[j][1] = u0[1];
        }
      }
      double k1d, k1q, k2d, k2q, k3d, k3q, k4d, k4q;
      deriv(i_d, i_q, u[0][0], u[0][1], we, k1d, k1q);
      deriv(i_d + 0.5 * h * k1d, i_q + 0.5 * h * k1q, u[1][0], u[1][1], we, k2d, k2q);
      deriv(i_d + 0.5 * h * k2d, i_q + 0.5 * h * k2q, u[1][0], u[1][1], we, k3d, k3q);
      deriv(i_d + h * k3d, i_q + h * k3q, u[2][0], u[2][1], we, k4d, k4q);
      i_d += h / 6 * (k1d + 2 * k2d + 2 * k3d + k4d);
      i_q += h / 6 * (k1q + 2 * k2q + 2 * k3q + k4q);
      const double tau = 1.5 * m_.p * (m_.psi + (m_.Ld - m_.Lq) * i_d) * i_q;
      tsum += tau;
      if (l_.mode == 1) {                         // polynomial static load, semi-implicit in w
        const double w = w_[k], sg = (w > 0) - (w < 0);
        const double tl = l_.a * sg + l_.b * w + l_.c * w * w * sg;
        w_[k] += h * (tau - tl) / (m_.J + l_.j_load);
      }
    }
    id_[k] = i_d; iq_[k] = i_q; tau_[k] = tsum / d_.substeps;
    th_[k] = std::remainder(th_[k] + we * Ts, 2 * M_PI);
  }

  std::size_t n_;
  MotorParams m_;
  DriveParams d_;
  LoadParams l_;
  std::vector<double> id_, iq_, zd_, zq_, vd_, vq_, w_, th_, tau_;
};

}  // namespace gemcpp
