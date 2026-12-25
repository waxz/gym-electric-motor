// Parameter identification for the GEM motor: from a datasheet, then from measurements.
//
//   A. fit_sheet(sheet)       reconcile a datasheet into one consistent motor: flux and torque saturation fitted to
//                             all of its numbers at once (Kt, Ke, no-load speed, rated and peak points), the Ke
//                             convention chosen by fit when the sheet does not state it
//   B. measurements           what no datasheet gives:
//      fit_rl                 R and L from a locked-rotor voltage step (u = R i + L di/dt, linear least squares)
//      fit_flux               flux from voltage vs speed at zero current (back-EMF test with the drive)
//      fit_mechanics          inertia, viscous and Coulomb friction from an acceleration run
//      fit_torque_map         flux, saturation, the drive's current-vector lag and losses from a torque map
//                             (held speed x current setpoint, as a dyno gives), with a steady-state FOC model
//
// The steady-state model (steady_torque) is the closed form of the FOC drive in steady state: current vector of
// commanded amplitude, rotated by the drive's lag omega_e * td (a late encoder), shrunk where the voltage limit
// u_dc/sqrt(3) is reached; torque with saturation, minus losses c + b omega. It is fast enough to fit thousands of
// points; tests/test_identify.cpp checks it against the full simulation: equal to 0.01 N m wherever the drive holds
// its current. Where a lagging drive meets the voltage limit, the simulated FocPi loses the current (its frame is off
// by the lag, the d-axis-priority limit then winds the current towards braking) and the closed form does not apply;
// `voltage_limited` marks those points.
// Everything is header-only and dependency-free (a small Levenberg-Marquardt below).
#pragma once
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "gem/datasheet.hpp"
#include "gem/motor.hpp"

namespace gem {

// ------------------------------------------------------------------ small dense least squares
// Solve A x = b (n x n, row-major) by Gaussian elimination with partial pivoting; A, b are copies.
inline std::vector<double> solve_dense(std::vector<double> A, std::vector<double> b) {
  const int n = int(b.size());
  for (int c = 0; c < n; ++c) {
    int piv = c;
    for (int r = c + 1; r < n; ++r)
      if (std::abs(A[r * n + c]) > std::abs(A[piv * n + c])) piv = r;
    if (std::abs(A[piv * n + c]) < 1e-300) return std::vector<double>(n, 0.0);
    if (piv != c) {
      for (int k = 0; k < n; ++k) std::swap(A[c * n + k], A[piv * n + k]);
      std::swap(b[c], b[piv]);
    }
    for (int r = c + 1; r < n; ++r) {
      const double f = A[r * n + c] / A[c * n + c];
      for (int k = c; k < n; ++k) A[r * n + k] -= f * A[c * n + k];
      b[r] -= f * b[c];
    }
  }
  std::vector<double> x(n);
  for (int r = n - 1; r >= 0; --r) {
    double s = b[r];
    for (int k = r + 1; k < n; ++k) s -= A[r * n + k] * x[k];
    x[r] = s / A[r * n + r];
  }
  return x;
}

// Linear least squares min |X beta - y|, X given as rows (normal equations; columns should be scaled sensibly).
inline std::vector<double> linear_lsq(const std::vector<std::vector<double>>& X, const std::vector<double>& y) {
  const int n = int(X.front().size());
  std::vector<double> A(n * n, 0.0), b(n, 0.0);
  for (std::size_t r = 0; r < X.size(); ++r)
    for (int i = 0; i < n; ++i) {
      b[i] += X[r][i] * y[r];
      for (int j = 0; j < n; ++j) A[i * n + j] += X[r][i] * X[r][j];
    }
  return solve_dense(A, b);
}

struct LsqResult {
  std::vector<double> x;
  double cost = 0;  // 0.5 sum r^2
  int iterations = 0;
};

// Levenberg-Marquardt with box bounds (clamping) and a forward-difference Jacobian. scale: typical size of each
// parameter (steps and damping are taken in scaled coordinates).
inline LsqResult lsq_fit(const std::function<std::vector<double>(const std::vector<double>&)>& f, std::vector<double> x,
                         const std::vector<double>& lo, const std::vector<double>& hi, const std::vector<double>& scale,
                         int max_iter = 200) {
  const int n = int(x.size());
  auto clamp = [&](std::vector<double>& v) { for (int i = 0; i < n; ++i) v[i] = std::clamp(v[i], lo[i], hi[i]); };
  auto cost = [](const std::vector<double>& r) { double s = 0; for (double v : r) s += v * v; return 0.5 * s; };
  clamp(x);
  std::vector<double> r = f(x);
  double c = cost(r), lambda = 1e-3;
  LsqResult out;
  for (int it = 0; it < max_iter; ++it) {
    out.iterations = it + 1;
    const int m = int(r.size());
    std::vector<double> J(m * n);   // in scaled coordinates
    for (int j = 0; j < n; ++j) {
      std::vector<double> xp = x;
      double h = 1e-6 * scale[j];
      xp[j] += h;
      if (xp[j] > hi[j]) xp[j] = x[j] - h, h = -h;
      const std::vector<double> rp = f(xp);
      for (int i = 0; i < m; ++i) J[i * n + j] = (rp[i] - r[i]) / h * scale[j];
    }
    std::vector<double> JtJ(n * n, 0.0), g(n, 0.0);
    for (int i = 0; i < m; ++i)
      for (int a = 0; a < n; ++a) {
        g[a] += J[i * n + a] * r[i];
        for (int b = 0; b < n; ++b) JtJ[a * n + b] += J[i * n + a] * J[i * n + b];
      }
    bool improved = false;
    for (int tries = 0; tries < 20 && !improved; ++tries) {
      std::vector<double> A = JtJ, rhs(n);
      for (int a = 0; a < n; ++a) A[a * n + a] += lambda * (1.0 + JtJ[a * n + a]), rhs[a] = -g[a];
      const std::vector<double> d = solve_dense(A, rhs);
      std::vector<double> xn = x;
      for (int a = 0; a < n; ++a) xn[a] += d[a] * scale[a];
      clamp(xn);
      const std::vector<double> rn = f(xn);
      const double cn = cost(rn);
      if (cn < c) {
        const bool tiny = c - cn < 1e-12 * (1 + c);
        x = xn, r = rn, c = cn, lambda = std::max(lambda / 3, 1e-12), improved = true;
        if (tiny) it = max_iter;  // converged
      } else {
        lambda *= 4;
      }
    }
    if (!improved) break;
  }
  out.x = x, out.cost = c;
  return out;
}

// ------------------------------------------------------------------ steady-state FOC drive model
struct SteadyModel {
  SynchronousMotor motor;   // includes kt_sat
  double td = 0;            // the drive's current-vector lag, s (a late encoder: the current lags the q axis)
  double loss_c = 0;        // Coulomb loss, N m (motor side)
  double loss_b = 0;        // viscous loss, N m s/rad (motor side)
};

// Current amplitude the drive can hold at mechanical speed w with commanded amplitude i_cmd (i_d* = 0, lag td),
// under the voltage limit u_dc/sqrt(3); and the resulting dq current.
inline Vec2 steady_current(const SteadyModel& s, double w, double i_cmd, double u_dc) {
  const SynchronousMotor& m = s.motor;
  const double we = m.p * w, delta = we * s.td, umax = u_dc / std::sqrt(3.0);
  const double sd = std::sin(delta), cd = std::cos(delta);   // i = I (sin delta, cos delta)
  const double ad = m.r_s * sd - we * m.l_q * cd, aq = m.r_s * cd + we * m.l_d * sd, bq = we * m.psi_p;
  const double A = ad * ad + aq * aq, B = aq * bq, C = bq * bq - umax * umax;
  double I = i_cmd;
  if (A * I * I + 2 * B * I + C > 0) {   // the commanded current needs more than the supply: largest feasible I
    const double disc = B * B - A * C;
    I = disc > 0 ? std::max(0.0, (-B + std::sqrt(disc)) / A) : 0.0;
    I = std::min(I, i_cmd);
  }
  return {I * sd, I * cd};
}
// Voltage the commanded current needs, as a fraction of the limit u_dc/sqrt(3) (> 1: the drive cannot hold it).
inline double voltage_use(const SteadyModel& s, double w, double i_cmd, double u_dc) {
  const SynchronousMotor& m = s.motor;
  const double we = m.p * w, delta = we * s.td;
  const double id = i_cmd * std::sin(delta), iq = i_cmd * std::cos(delta);
  const double ud = m.r_s * id - we * m.l_q * iq, uq = m.r_s * iq + we * (m.l_d * id + m.psi_p);
  return std::hypot(ud, uq) / (u_dc / std::sqrt(3.0));
}
// True if the closed form should not be trusted at this point: the commanded current needs more than `margin` of the
// available voltage. With a lagging drive the simulated FocPi already loses the current at about 90 %.
inline bool voltage_limited(const SteadyModel& s, double w, double i_cmd, double u_dc, double margin = 0.9) {
  return voltage_use(s, w, i_cmd, u_dc) > margin;
}
// Shaft torque (motor side) after losses, clamped at 0 as a dyno brake measures it.
inline double steady_torque(const SteadyModel& s, double w, double i_cmd, double u_dc) {
  const Vec2 i = steady_current(s, w, i_cmd, u_dc);
  return std::max(0.0, s.motor.torque(i) - (w > 0 ? s.loss_c : 0.0) - s.loss_b * w);
}
// Speed at which the voltage limit leaves just i_noload of current (no-load speed), by bisection.
inline double steady_noload_speed(const SteadyModel& s, double u_dc, double i_noload) {
  const double w_hi0 = 2 * u_dc / (std::sqrt(3.0) * s.motor.p * std::max(s.motor.psi_p, 1e-9));
  double lo = 0, hi = w_hi0;
  for (int k = 0; k < 80; ++k) {
    const double mid = 0.5 * (lo + hi);
    const Vec2 i = steady_current(s, mid, std::max(i_noload, 1e-6), u_dc);
    (std::hypot(i[0], i[1]) >= 0.999 * std::max(i_noload, 1e-6) ? lo : hi) = mid;
  }
  return lo;
}

// ------------------------------------------------------------------ A. reconcile a datasheet
struct SheetFit {
  SynchronousMotor motor;               // flux and kt_sat fitted; R, L, p from the sheet
  KeConvention ke_used = KeConvention::Unstated;
  std::vector<SheetCheck> before, after;   // the sheet's numbers vs the plain conversion, and vs the fitted motor
  double max_before = 0, max_after = 0;    // largest |relative error|
};

// The sheet's numbers predicted by a motor (with the same steady-state drive model for speeds and torques).
inline std::vector<SheetCheck> predict_sheet(const ActuatorSheet& s, const SynchronousMotor& m, KeConvention conv) {
  std::vector<SheetCheck> c;
  SteadyModel sm{m, 0, 0, 0};
  const double N = s.gear;
  if (s.kt > 0) {
    double kt = 1.5 * m.p * m.psi_p;   // low-current, N m/A_pk, motor side
    if (s.basis == Basis::Rms) kt *= std::sqrt(2.0);
    c.push_back({"Kt", s.kt, kt * (s.kt_side == Side::Output ? N : 1.0)});
  }
  if (s.ke_krpm > 0) {
    double ke = std::sqrt(3.0) * m.p * m.psi_p * (1000 * 2 * M_PI / 60);   // V_ll,pk per krpm
    if (conv == KeConvention::LineRms) ke /= std::sqrt(2.0);
    c.push_back({"Ke", s.ke_krpm, ke});
  }
  if (s.n_noload > 0 && s.u_rated > 0)
    c.push_back({"no-load speed", s.n_noload,
                 steady_noload_speed(sm, s.u_rated, to_peak(s, s.i_noload)) * 60 / (2 * M_PI) / N});
  if (s.t_rated > 0 && s.i_rated > 0)
    c.push_back({"rated torque", s.t_rated, steady_torque(sm, s.n_rated * N * 2 * M_PI / 60, to_peak(s, s.i_rated), s.u_rated) * N});
  if (s.t_peak > 0 && s.i_peak > 0)
    c.push_back({"peak torque", s.t_peak, steady_torque(sm, 0.0, to_peak(s, s.i_peak), s.u_rated) * N});
  return c;
}

inline SheetFit fit_sheet(const ActuatorSheet& s) {
  SheetFit out;
  const SynchronousMotor m0 = to_motor(s);
  auto worst = [](const std::vector<SheetCheck>& v) { double w = 0; for (auto& c : v) w = std::max(w, std::abs(c.rel_error())); return w; };
  std::vector<KeConvention> convs = {s.ke_conv};
  if (s.ke_krpm > 0 && !s.ke_conv_stated) convs = {KeConvention::LinePeak, KeConvention::LineRms};
  out.before = predict_sheet(s, m0, s.ke_conv), out.max_before = worst(out.before);
  double best = std::numeric_limits<double>::infinity();
  const double i_max = s.i_peak > 0 ? to_peak(s, s.i_peak) : (s.i_rated > 0 ? 3 * to_peak(s, s.i_rated) : 50.0);
  for (KeConvention conv : convs) {
    auto residuals = [&](const std::vector<double>& x) {
      SynchronousMotor m = m0;
      m.psi_p = x[0], m.kt_sat = x[1];
      std::vector<double> r;
      for (auto& c : predict_sheet(s, m, conv)) r.push_back(c.rel_error());
      return r;
    };
    auto fit = lsq_fit(residuals, {m0.psi_p, 0.0}, {0.3 * m0.psi_p, 0.0}, {3 * m0.psi_p, 0.8 / i_max},
                       {0.1 * m0.psi_p, 0.05 / i_max});
    if (fit.cost < best) {
      best = fit.cost;
      out.motor = m0, out.motor.psi_p = fit.x[0], out.motor.kt_sat = fit.x[1], out.ke_used = conv;
    }
  }
  out.after = predict_sheet(s, out.motor, out.ke_used), out.max_after = worst(out.after);
  return out;
}

// ------------------------------------------------------------------ B. from measurements
// R and L from a locked-rotor voltage step on one axis: u = R i + L di/dt (central differences).
struct RLFit { double r, l; };
inline RLFit fit_rl(const std::vector<double>& t, const std::vector<double>& u, const std::vector<double>& i) {
  std::vector<std::vector<double>> X;
  std::vector<double> y;
  for (std::size_t k = 1; k + 1 < t.size(); ++k) {
    const double didt = (i[k + 1] - i[k - 1]) / (t[k + 1] - t[k - 1]);
    X.push_back({i[k], didt * 1e-4});   // scale the L column (L ~ 1e-4 H)
    y.push_back(u[k]);
  }
  const auto b = linear_lsq(X, y);
  return {b[0], b[1] * 1e-4};
}

// Flux from the drive's voltage magnitude at zero current and several speeds: |u| = p psi w (+ any offset).
inline double fit_flux(const std::vector<double>& w, const std::vector<double>& u_mag, double pole_pairs) {
  std::vector<std::vector<double>> X;
  for (double v : w) X.push_back({pole_pairs * v, 1.0});
  return linear_lsq(X, u_mag)[0];
}

// Mechanics from an acceleration run: T = J dw/dt + b w + c sign(w). T is the motor torque (e.g. Kt i_q).
struct MechFit { double j, b, c; };
inline MechFit fit_mechanics(const std::vector<double>& t, const std::vector<double>& w, const std::vector<double>& T) {
  std::vector<std::vector<double>> X;
  std::vector<double> y;
  for (std::size_t k = 1; k + 1 < t.size(); ++k) {
    const double a = (w[k + 1] - w[k - 1]) / (t[k + 1] - t[k - 1]);
    X.push_back({a * 1e-3, w[k], w[k] > 0 ? 1.0 : (w[k] < 0 ? -1.0 : 0.0)});
    y.push_back(T[k]);
  }
  const auto b = linear_lsq(X, y);
  return {b[0] * 1e-3, b[1], b[2]};
}

// A torque map point: held mechanical speed (rad/s, motor side), commanded current amplitude (A), supply (V),
// measured shaft torque (N m, motor side).
struct MapPoint { double w, i_cmd, u_dc, torque; };
struct MapFitOptions { bool psi = true, sat = true, td = true, loss_c = true, loss_b = true; };
struct MapFit {
  SteadyModel model;
  double rmse = 0, rms = 0;   // fit residual and the RMS of the measured torque
  int iterations = 0;
};
inline double map_rmse(const SteadyModel& s, const std::vector<MapPoint>& pts, double* rms = nullptr) {
  double se = 0, ss = 0;
  for (auto& p : pts) {
    const double e = steady_torque(s, p.w, p.i_cmd, p.u_dc) - p.torque;
    se += e * e, ss += p.torque * p.torque;
  }
  if (rms) *rms = std::sqrt(ss / pts.size());
  return std::sqrt(se / pts.size());
}
// Fit the selected parameters of `init` (R, L, p fixed) to the map.
inline MapFit fit_torque_map(const std::vector<MapPoint>& pts, const SteadyModel& init, MapFitOptions o = {}) {
  std::vector<double*> refs;
  SteadyModel s = init;
  std::vector<double> lo, hi, sc;
  const double psi0 = init.motor.psi_p;
  auto add = [&](bool on, double* v, double l, double h, double scale) {
    if (on) refs.push_back(v), lo.push_back(l), hi.push_back(h), sc.push_back(scale);
  };
  add(o.psi, &s.motor.psi_p, 0.3 * psi0, 3 * psi0, 0.1 * psi0);
  add(o.sat, &s.motor.kt_sat, 0.0, 0.05, 1e-3);
  add(o.td, &s.td, 0.0, 3e-3, 1e-4);
  add(o.loss_c, &s.loss_c, 0.0, 1.0, 1e-2);
  add(o.loss_b, &s.loss_b, 0.0, 0.1, 1e-3);
  std::vector<double> x0;
  for (double* r : refs) x0.push_back(*r);
  auto residuals = [&](const std::vector<double>& x) {
    for (std::size_t k = 0; k < refs.size(); ++k) *refs[k] = x[k];
    std::vector<double> r;
    for (auto& p : pts) r.push_back(steady_torque(s, p.w, p.i_cmd, p.u_dc) - p.torque);
    return r;
  };
  auto fit = lsq_fit(residuals, x0, lo, hi, sc);
  for (std::size_t k = 0; k < refs.size(); ++k) *refs[k] = fit.x[k];
  MapFit out;
  out.model = s, out.iterations = fit.iterations, out.rmse = map_rmse(s, pts, &out.rms);
  return out;
}

}  // namespace gem
