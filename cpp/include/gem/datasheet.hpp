// Robot-actuator datasheets as published, with their conventions, converted to SynchronousMotor parameters, plus the
// consistency checks a datasheet should pass before it is trusted:
//   - torque constant vs back-EMF constant (for a sinusoidal PMSM, Kt[N m/A_rms] = sqrt(3) Ke[V_ll,rms s/rad]);
//   - no-load speed vs supply (SVPWM reaches a line-to-line peak of u_dc);
//   - peak torque vs Kt x peak current; electrical time constant vs L/R; Km vs Kt / sqrt(copper loss).
// Sheets mix conventions (line-to-line vs phase, RMS vs peak, motor vs output side) and often do not say which one
// they use. Every entry records what the sheet states; `assumed` lists what we had to decide. motor-cookbook
// chapter 3 explains the conventions; examples/datasheet_check.cpp runs every entry through the checks and the
// simulator.
#pragma once
#include <cmath>
#include <string>
#include <vector>

#include "gem/motor.hpp"

namespace gem {

enum class Side { Motor, Output, Unstated };
enum class Basis { Rms, Peak, Dc, Unstated };          // current basis of Kt and currents
enum class KeConvention { LineRms, LinePeak, Unstated };  // back-EMF constant per krpm of the motor shaft

struct ActuatorSheet {
  std::string name, source, assumed;
  double u_rated = 0;        // V
  double gear = 1;           // reduction ratio N (output speed = motor speed / N)
  int pole_pairs = 0;        // 0: not stated
  double r_ll = 0;           // line-to-line resistance, ohm (0: not stated)
  double l_ll = 0;           // line-to-line inductance, H (0: not stated)
  double kt = 0;             // torque constant as stated, N m/A
  Side kt_side = Side::Unstated;
  Basis basis = Basis::Unstated;   // of kt and of the currents below
  double ke_krpm = 0;        // back-EMF constant, V per 1000 rpm of the motor shaft (0: not stated)
  KeConvention ke_conv = KeConvention::Unstated;
  bool ke_conv_stated = false;   // true if the sheet says RMS or peak; else ke_conv is our assumption
  double kv = 0;             // rpm/V (0: not stated)
  double t_rated = 0, t_peak = 0;   // N m at the output
  double i_rated = 0, i_peak = 0;   // A (basis above), 0: not stated
  double i_noload = 0;              // A
  double n_noload = 0, n_rated = 0; // rpm at the output
  double km = 0;             // N m / sqrt(W), motor side (0: not stated)
  double tau_e = 0;          // electrical time constant, s (0: not stated)
  double j_rotor = 0;        // rotor inertia, kg m^2, motor side (0: not stated)

  bool simulatable() const { return pole_pairs > 0 && r_ll > 0 && l_ll > 0 && (ke_krpm > 0 || kv > 0 || kt > 0); }
};

// Torque constant at the motor shaft, N m per ampere of peak phase current (GEM's i_q is the peak phase current).
inline double kt_motor_peak(const ActuatorSheet& s) {
  double kt = s.kt / (s.kt_side == Side::Output ? s.gear : 1.0);
  if (s.basis == Basis::Rms) kt /= std::sqrt(2.0);  // N m/A_rms -> N m/A_pk
  return kt;
}
// Current in GEM's convention (peak phase current) from a sheet current.
inline double to_peak(const ActuatorSheet& s, double i) { return s.basis == Basis::Rms ? i * std::sqrt(2.0) : i; }

// Line-to-line peak back-EMF per mechanical rad/s, from Ke (with its convention) or else from Kv (a Kv in rpm/V is
// the reciprocal of a line-to-line *peak* constant: the speed at which the line-to-line peak equals the supply).
inline double ke_ll_peak(const ActuatorSheet& s) {
  const double krpm = 1000 * 2 * M_PI / 60;
  if (s.ke_krpm > 0) return s.ke_krpm / krpm * (s.ke_conv == KeConvention::LineRms ? std::sqrt(2.0) : 1.0);
  if (s.kv > 0) return 1.0 / (s.kv * 2 * M_PI / 60);
  return 0;
}

// The GEM motor: R and L per phase (wye) = half the line-to-line values. Magnet flux from the back-EMF constant when
// the sheet states its convention (phase peak = p omega psi, line peak = sqrt(3) of that); otherwise from the torque
// constant (T = 1.5 p psi i_q), since a robot simulator needs torque right first; Ke as a last resort.
inline SynchronousMotor to_motor(const ActuatorSheet& s) {
  SynchronousMotor m;
  m.p = s.pole_pairs;
  m.r_s = s.r_ll / 2;
  m.l_d = m.l_q = s.l_ll / 2;
  const double ke = ke_ll_peak(s);
  const bool use_ke = ke > 0 && (s.ke_conv_stated || s.kt <= 0);
  m.psi_p = use_ke ? ke / (std::sqrt(3.0) * s.pole_pairs) : kt_motor_peak(s) / (1.5 * s.pole_pairs);
  m.j_rotor = s.j_rotor > 0 ? s.j_rotor : 1e-5;
  return m;
}

struct SheetCheck {
  std::string what;
  double stated, implied;   // implied: computed from other entries of the same sheet
  double rel_error() const { return stated != 0 ? (implied - stated) / stated : 0; }
};

// Each check compares a stated value with the value implied by the rest of the sheet.
inline std::vector<SheetCheck> check_sheet(const ActuatorSheet& s) {
  std::vector<SheetCheck> c;
  const double ke = ke_ll_peak(s);                 // V_ll,pk s/rad
  const double N = s.gear;
  if (ke > 0 && s.kt > 0) {
    // sinusoidal PMSM: T = 1.5 p psi i_pk and e_ll,pk = sqrt(3) p psi omega -> Kt_pk = (sqrt(3)/2) ke_ll,pk
    auto implied_kt = [&](double ke_pk) {
      return std::sqrt(3.0) / 2 * ke_pk * (s.basis == Basis::Rms ? std::sqrt(2.0) : 1.0) * (s.kt_side == Side::Output ? N : 1.0);
    };
    if (s.ke_conv_stated) {
      c.push_back({"Kt from the back-EMF constant", s.kt, implied_kt(ke)});
    } else {  // the convention is ours: show both readings; the closer one is probably the sheet's
      const double k_as_peak = s.ke_conv == KeConvention::LineRms ? ke / std::sqrt(2.0) : ke;
      c.push_back({"Kt from Ke, if Ke is a line-to-line peak", s.kt, implied_kt(k_as_peak)});
      c.push_back({"Kt from Ke, if Ke is a line-to-line RMS", s.kt, implied_kt(k_as_peak * std::sqrt(2.0))});
    }
  }
  if (ke > 0 && s.n_noload > 0 && s.u_rated > 0 && s.ke_krpm > 0)  // (a Kv alone is defined by the no-load speed)
    c.push_back({"no-load speed from the supply (rpm, output)", s.n_noload, s.u_rated / ke * 60 / (2 * M_PI) / N});
  if (s.kt > 0 && s.i_peak > 0 && s.t_peak > 0)
    c.push_back({"peak torque = Kt x peak current (N m)", s.t_peak, kt_motor_peak(s) * to_peak(s, s.i_peak) * N});
  if (s.kt > 0 && s.i_rated > 0 && s.t_rated > 0)
    c.push_back({"rated torque = Kt x rated current (N m)", s.t_rated, kt_motor_peak(s) * to_peak(s, s.i_rated) * N});
  if (s.tau_e > 0 && s.r_ll > 0 && s.l_ll > 0) c.push_back({"electrical time constant L/R (ms)", 1e3 * s.tau_e, 1e3 * s.l_ll / s.r_ll});
  if (s.km > 0 && s.kt > 0 && s.r_ll > 0) {
    // Km = T / sqrt(P_cu) with P_cu = 3 I_rms^2 R_phase = 1.5 R_ll I_rms^2 (motor-side torque)
    double kt_rms = kt_motor_peak(s) * std::sqrt(2.0);
    c.push_back({"Km = Kt / sqrt(1.5 R_ll)", s.km, kt_rms / std::sqrt(1.5 * s.r_ll)});
  }
  return c;
}

// ------------------------------------------------------------------------------------------------------------------
// The library. Values exactly as published; units converted to SI only. Read 2026-12-26.
inline std::vector<ActuatorSheet> datasheet_library() {
  std::vector<ActuatorSheet> v;
  const std::string rs = "RobStride Product Specification Document 2025-06-26 (RobStride Dynamics), via Seeed Studio";
  const std::string rs_ke = "Ke printed as 'Vrms/rpm' (0.095/0.096) read as V_rms per 1000 motor rpm (9.5/9.6), as the "
                            "other RobStride sheets and Kt imply; Ke line-to-line RMS; Kt at the output per A_rms; "
                            "inductance read as line-to-line";
  const std::string rs_std = "Ke line-to-line RMS; Kt at the output per A_rms; inductance read as line-to-line";
  auto add_rs = [&](std::string name, double u, double N, int poles, double r, double l, double kt, double ke, double tr,
                    double tp, double ir, double ip, double inl, double nnl, double nr, const std::string& asm_) {
    ActuatorSheet s;
    s.name = name, s.source = rs, s.assumed = asm_;
    s.u_rated = u, s.gear = N, s.pole_pairs = poles / 2, s.r_ll = r, s.l_ll = l, s.kt = kt, s.kt_side = Side::Output;
    s.basis = Basis::Rms, s.ke_krpm = ke, s.ke_conv = KeConvention::LineRms, s.ke_conv_stated = true;
    s.t_rated = tr, s.t_peak = tp;
    s.i_rated = ir / std::sqrt(2.0), s.i_peak = ip / std::sqrt(2.0);  // phase currents are given in A_pk
    s.i_noload = inl, s.n_noload = nnl, s.n_rated = nr;
    v.push_back(s);
  };
  //      name            V    N     poles R_ll   L_ll      Kt    Ke    T_r  T_pk  I_r(pk) I_pk(pk) I_0   n_0  n_r
  add_rs("RobStride 00", 48, 10.0, 28, 1.50, 750e-6, 1.48, 9.5, 5, 14, 4.7, 15.5, 0.5, 315, 100, rs_ke);
  add_rs("RobStride 01", 36, 7.75, 28, 0.55, 486e-6, 1.22, 9.6, 6, 17, 7.0, 23.0, 0.5, 315, 275, rs_ke);
  add_rs("RobStride 02", 48, 7.75, 28, 0.55, 486e-6, 1.22, 9.6, 6, 17, 7.0, 23.0, 0.5, 410, 100, rs_ke);
  add_rs("RobStride 03", 48, 9.0, 42, 0.39, 275e-6, 2.36, 17.0, 20, 60, 13.0, 43.0, 0.6, 195, 100, rs_std);
  add_rs("RobStride 04", 48, 9.0, 42, 0.16, 211e-6, 2.10, 16.9, 40, 120, 27.0, 90.0, 0.7, 200, 100, rs_std);
  add_rs("RobStride 05", 48, 7.75, 20, 2.72, 813e-6, 0.94, 7.4, 1.6, 5.5, 2.4, 11.0, 0.14, 480, 100, rs_std);
  add_rs("RobStride 06", 48, 9.0, 28, 0.23, 165e-6, 1.10, 7.6, 11, 36, 14.3, 57.0, 0.98, 480, 100, rs_std);

  const std::string cm = "CubeMars AK series product drawings (cubemars.com, file 20230703/1688352405877552.pdf)";
  {
    ActuatorSheet s;
    s.name = "CubeMars AK60-6 V3.0 KV80", s.source = cm;
    s.assumed = "Kt motor side, 'ADC' currents taken as q-axis amplitude; Ke = 1000/Kv (line-to-line peak); 48 V column";
    s.u_rated = 48, s.gear = 6, s.pole_pairs = 14, s.r_ll = 0.595, s.l_ll = 676e-6, s.kt = 0.135, s.kt_side = Side::Motor;
    s.basis = Basis::Dc, s.ke_krpm = 12.5, s.ke_conv = KeConvention::LinePeak, s.kv = 80, s.t_rated = 3, s.t_peak = 9;
    s.i_rated = 3.8, s.i_peak = 11.2, s.n_rated = 490, s.km = 0.15, s.tau_e = 0.69e-3;
    v.push_back(s);
  }
  {
    ActuatorSheet s;
    s.name = "CubeMars AK10-9 V3.0 KV60", s.source = cm;
    s.assumed = "Kt motor side, 'ADC' currents taken as q-axis amplitude; Ke = 1000/Kv (line-to-line peak)";
    s.u_rated = 48, s.gear = 9, s.pole_pairs = 21, s.r_ll = 0.248, s.l_ll = 213e-6, s.kt = 0.16, s.kt_side = Side::Motor;
    s.basis = Basis::Dc, s.ke_krpm = 16.7, s.ke_conv = KeConvention::LinePeak, s.kv = 60, s.t_rated = 18, s.t_peak = 53;
    s.i_rated = 10.7, s.i_peak = 31.9, s.n_rated = 235, s.km = 0.32, s.tau_e = 0.93e-3;
    v.push_back(s);
  }
  {
    ActuatorSheet s;
    s.name = "CubeMars AK80-9 KV100", s.source = "cubemars.com/goods.php?id=982 (product page)";
    s.assumed = "Kt side not stated, taken as motor side; Ke 10.5 V/krpm taken as line-to-line peak (= 1000/Kv)";
    s.u_rated = 48, s.gear = 9, s.pole_pairs = 21, s.r_ll = 0.170, s.l_ll = 57e-6, s.kt = 0.105, s.kt_side = Side::Motor;
    s.basis = Basis::Dc, s.ke_krpm = 10.5, s.ke_conv = KeConvention::LinePeak, s.kv = 100, s.t_rated = 9, s.t_peak = 18;
    s.i_rated = 10.3, s.i_peak = 22.3, s.n_noload = 533, s.n_rated = 390, s.km = 0.25, s.tau_e = 0.34e-3, s.j_rotor = 607e-7;
    v.push_back(s);
  }
  const std::string mya = "MyActuator RMD-X V2 Series Product Manual (A00085 / A00083)";
  for (auto [nm, R, L, kt, kv, tr, ir, n0, nr] : std::vector<std::tuple<const char*, double, double, double, double, double, double, double, double>>{
           {"MyActuator RMD-X8 PRO V2 1:9", 0.54, 0.28e-3, 2.60, 30, 13, 5.0, 160, 122},
           {"MyActuator RMD-X8 V2 1:9", 0.40, 0.22e-3, 2.09, 40, 9, 4.3, 215, 170}}) {
    ActuatorSheet s;
    s.name = nm, s.source = mya;
    s.assumed = "'Resistance' (unlabelled) taken as line-to-line; Kt at the output, current basis unstated (amplitude)";
    s.u_rated = 48, s.gear = 9, s.pole_pairs = 21, s.r_ll = R, s.l_ll = L, s.kt = kt, s.kt_side = Side::Output;
    s.basis = Basis::Unstated, s.kv = kv, s.t_rated = tr, s.i_rated = ir, s.n_noload = n0, s.n_rated = nr;
    v.push_back(s);
  }
  {
    ActuatorSheet s;
    s.name = "T-motor U8Lite KV100 (direct drive)";
    s.source = "R, L: Lee et al. terminal values; p: Hsieh, Yeon, Herr 2023 (U8 dyno data); Kv: T-motor";
    s.assumed = "terminal R, L as line-to-line; Kv as line-to-line peak";
    s.u_rated = 24, s.gear = 1, s.pole_pairs = 21, s.r_ll = 0.186, s.l_ll = 138e-6, s.kv = 100;
    v.push_back(s);
  }
  {
    ActuatorSheet s;
    s.name = "maxon EC 45 flat 70 W, 48 V (651616)", s.source = "maxon catalog 2021, p. 299";
    s.assumed = "maxon convention: Kt motor side, Kt x Kv = 30000/pi exactly (block commutation, DC current), so Kv "
                "is taken as stated (line-to-line peak); sinusoidal FOC then gives sqrt(3)/2 of the block-commutation Kt";
    s.u_rated = 48, s.gear = 1, s.pole_pairs = 8, s.r_ll = 3.070, s.l_ll = 1.210e-3, s.kt = 0.0808, s.kt_side = Side::Motor;
    s.basis = Basis::Dc, s.kv = 118, s.ke_conv = KeConvention::LinePeak, s.ke_conv_stated = true, s.t_rated = 0.112, s.i_rated = 1.41, s.t_peak = 1.260, s.i_peak = 16, s.n_noload = 5580,
    s.n_rated = 4750, s.j_rotor = 181e-7;
    v.push_back(s);
  }
  {
    ActuatorSheet s;
    s.name = "Unitree GO-M8010-6", s.source = "unitree.com/go1/motor, manual v1.2 (2022.09)";
    s.assumed = "Kt side not stated: output side (Kt x 40 A = 25.6 N m vs 23.7 N m peak); no R, L or pole pairs "
                "published: not simulatable from the sheet";
    s.u_rated = 24, s.gear = 6.33, s.kt = 0.63895, s.kt_side = Side::Output, s.t_peak = 23.7, s.i_peak = 40.0, s.n_noload = 30.0 * 60 / (2 * M_PI);
    v.push_back(s);
  }
  return v;
}

}  // namespace gem
