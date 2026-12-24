// Joint-level control on top of the FOC current loop, for testing robot-joint controllers in C++.
//
//   outer:  AdmittanceController (compliance) | ImpedanceController | ForceController      <- interaction torque, encoder
//   middle: CascadePositionController (P -> velocity PI) | MitController (kp, kd, q*, dq*, tau_ff)
//   inner:  FOC current loop (any CurrentController, e.g. FocPi), every PWM period
//   plant:  SynchronousMotorSystem with Load::robot_joint (gear, link, gravity, friction, wall, external torque)
//
// Joint controllers return a joint torque command; JointBench converts it to i_q* = tau / (N kt eta), runs the joint
// controller every `outer_divider` control periods and the current controller every period.
#pragma once
#include <algorithm>
#include <cmath>
#include <functional>
#include <random>
#include <vector>

#include "gem/controller.hpp"
#include "gem/sensors.hpp"
#include "gem/system.hpp"

namespace gem {

struct JointMeasurement {
  double t = 0;
  double q = 0, dq = 0;          // joint angle and speed (from the motor encoder through the gear)
  double tau_interaction = 0;    // torque the joint exerts on the world (end-effector force/torque sensor), N m
  double i_q = 0;                // measured q-axis current, A
};

struct JointCommand {
  double q = 0, dq = 0, ddq = 0;   // desired joint trajectory
  double tau_ff = 0;               // feed-forward torque, N m
  double kp = 0, kd = 0;           // MIT mode gains (sent with every command)
  double tau_contact = 0;          // desired interaction torque for force control, N m
};

class JointController {
 public:
  virtual ~JointController() = default;
  virtual void reset() {}
  // joint torque command for this update; dt = time since the last update
  virtual double torque(const JointMeasurement& m, const JointCommand& c, double dt) = 0;
};

// MIT mode: tau = kp (q* - q) + kd (dq* - dq) + tau_ff, with the gains in the command (QDD drives run this in firmware).
class MitController : public JointController {
 public:
  double torque(const JointMeasurement& m, const JointCommand& c, double) override {
    return c.kp * (c.q - m.q) + c.kd * (c.dq - m.dq) + c.tau_ff;
  }
};

// Traditional position servo: position P -> velocity PI with anti-windup -> torque.
class CascadePositionController : public JointController {
 public:
  struct Params {
    double kp_pos = 60.0;    // 1/s: velocity reference per position error
    double kv = 2.0;         // N m s/rad
    double ki_v = 40.0;      // N m/rad: integral of the velocity error
    double tau_max = 30.0;   // N m
  };
  explicit CascadePositionController(Params p) : p_(p) {}
  void reset() override { integ_ = 0; }
  double torque(const JointMeasurement& m, const JointCommand& c, double dt) override {
    const double v_ref = c.dq + p_.kp_pos * (c.q - m.q);
    const double e_v = v_ref - m.dq;
    const double raw = p_.kv * e_v + integ_ + c.tau_ff;
    const double tau = std::clamp(raw, -p_.tau_max, p_.tau_max);
    if (raw == tau) integ_ += p_.ki_v * e_v * dt;   // conditional integration
    return tau;
  }

 private:
  Params p_;
  double integ_ = 0;
};

// Model compensation used by the impedance and force controllers (joint-side estimates of the plant).
struct JointModel {
  double gravity_torque = 0, viscous = 0, coulomb = 0, inertia = 0;
  double compensation(double q, double dq, double ddq) const {
    return gravity_torque * std::sin(q) + viscous * dq + coulomb * std::tanh(dq / 0.01) + inertia * ddq;
  }
};

// Impedance control: render stiffness K and damping D around the desired trajectory, with the joint's own gravity,
// friction and inertia compensated, so that the environment feels K and D (not K, D plus the robot's dynamics).
class ImpedanceController : public JointController {
 public:
  struct Params {
    double K = 50.0, D = 2.0;   // N m/rad, N m s/rad
    JointModel model;
  };
  explicit ImpedanceController(Params p) : p_(p) {}
  double torque(const JointMeasurement& m, const JointCommand& c, double) override {
    return p_.K * (c.q - m.q) + p_.D * (c.dq - m.dq) + p_.model.compensation(m.q, m.dq, c.ddq) + c.tau_ff;
  }

 private:
  Params p_;
};

// Compliance (admittance) control: the measured external torque (-tau_interaction) drives a virtual
// mass-spring-damper Ma x'' + Da x' + Ka (x - q*) = tau_ext; an inner (stiff) position controller tracks x.
class AdmittanceController : public JointController {
 public:
  struct Params {
    double Ma = 0.05, Da = 2.0, Ka = 20.0;   // kg m^2, N m s/rad, N m/rad
  };
  AdmittanceController(Params p, JointController& inner) : p_(p), inner_(inner) {}
  void reset() override {
    started_ = false;
    inner_.reset();
  }
  double torque(const JointMeasurement& m, const JointCommand& c, double dt) override {
    if (!started_) {
      x_ = c.q;
      v_ = c.dq;
      started_ = true;
    }
    const double tau_ext = -m.tau_interaction;
    const double acc = (tau_ext - p_.Da * (v_ - c.dq) - p_.Ka * (x_ - c.q)) / p_.Ma;
    v_ += acc * dt;   // semi-implicit Euler
    x_ += v_ * dt;
    JointCommand inner = c;
    inner.q = x_;
    inner.dq = v_;
    return inner_.torque(m, inner, dt);
  }
  double virtual_position() const { return x_; }

 private:
  Params p_;
  JointController& inner_;
  double x_ = 0, v_ = 0;
  bool started_ = false;
};

// Force control: drive the interaction torque to c.tau_contact with feed-forward + PI on the force error, velocity
// damping (needed for stability against stiff contact) and gravity compensation.
class ForceController : public JointController {
 public:
  struct Params {
    double kf = 0.5;        // proportional gain on the force error (dimensionless)
    double ki = 20.0;       // 1/s: integral gain on the force error
    double kd = 0.6;        // N m s/rad: velocity damping
    JointModel model;
  };
  explicit ForceController(Params p) : p_(p) {}
  void reset() override { integ_ = 0; }
  double torque(const JointMeasurement& m, const JointCommand& c, double dt) override {
    const double e = c.tau_contact - m.tau_interaction;
    integ_ += p_.ki * e * dt;
    return c.tau_contact + p_.kf * e + integ_ - p_.kd * m.dq + p_.model.compensation(m.q, m.dq, 0.0);
  }

 private:
  Params p_;
  double integ_ = 0;
};

// Joint-level sensing on top of the FOC SensorModel (which supplies the encoder angle, speed and phase currents).
struct JointSensors {
  bool torque_sensor = true;      // true: end-effector F/T sensor; false: estimate from current, N kt i_q
  double torque_noise = 0.0;      // N m, standard deviation
  double torque_offset = 0.0;     // N m
  unsigned seed = 7;
};

struct JointBenchConfig {
  int outer_divider = 20;   // control periods per joint-controller update (20 at 20 kHz -> 1 kHz)
  double i_max = 40.0;      // A
  double efficiency = 1.0;  // gearbox efficiency used for the torque -> current conversion
  int log_divider = 0;      // control periods per logged sample (0: log at the joint-controller rate)
};

struct JointTrace {
  std::vector<double> t, q, dq, q_cmd, tau_cmd, tau_motor, tau_contact, tau_ext, tau_measured, i_q, i_q_ref;
};

class JointBench {
 public:
  JointBench(ContPMSMSystem system, CurrentController& foc, SensorModel foc_sensors = {}, JointSensors js = {},
             JointBenchConfig cfg = {})
      : sys_(std::move(system)), foc_(foc), sens_(foc_sensors), js_(js), cfg_(cfg) {}

  JointTrace run(JointController& ctrl, const std::function<JointCommand(double)>& command, double duration) {
    sys_.reset();
    sens_.reset();
    foc_.reset();
    ctrl.reset();
    rng_.seed(js_.seed);
    const SynchronousMotor& mot = sys_.motor();
    const double N = sys_.load().joint.gear_ratio, kt = 1.5 * mot.p * mot.psi_p;
    const double tau_s = sys_.config().tau, dt_outer = cfg_.outer_divider * tau_s;
    const int steps = int(std::round(duration / tau_s));
    double iq_ref = 0, tau_cmd = 0, q_cmd = 0, tau_c = 0, tau_e = 0, tau_int = 0;
    const int log_div = cfg_.log_divider > 0 ? cfg_.log_divider : cfg_.outer_divider;
    JointTrace tr;
    for (int k = 0; k < steps; ++k) {
      const Measurement m = sens_.sample(sys_);
      const Vec2 i_meas = abc_to_dq(m.i_abc, m.theta_e);
      if (k % cfg_.outer_divider == 0) {
        JointMeasurement jm;
        jm.t = m.t;
        jm.q = m.theta_m / N;
        jm.dq = m.omega_m / N;
        jm.i_q = i_meas[1];
        const double q_true = sys_.theta_m_raw() / N, dq_true = sys_.omega_raw() / N;
        tau_c = sys_.load().contact_torque(q_true, dq_true);
        tau_e = sys_.load().external_torque(sys_.time());
        tau_int = js_.torque_sensor ? tau_c - tau_e : N * kt * cfg_.efficiency * i_meas[1];
        tau_int += js_.torque_offset + (js_.torque_noise > 0 ? js_.torque_noise * normal_(rng_) : 0.0);
        jm.tau_interaction = tau_int;
        const JointCommand c = command(m.t);
        tau_cmd = ctrl.torque(jm, c, dt_outer);
        q_cmd = c.q;
        iq_ref = std::clamp(tau_cmd / (N * kt * cfg_.efficiency), -cfg_.i_max, cfg_.i_max);
      }
      if (k % log_div == 0) {
        const double q_true = sys_.theta_m_raw() / N, dq_true = sys_.omega_raw() / N;
        tr.t.push_back(m.t);
        tr.q.push_back(q_true);
        tr.dq.push_back(dq_true);
        tr.q_cmd.push_back(q_cmd);
        tr.tau_cmd.push_back(tau_cmd);
        tr.tau_motor.push_back(N * sys_.state().torque);
        tr.tau_contact.push_back(tau_c);
        tr.tau_ext.push_back(tau_e);
        tr.tau_measured.push_back(tau_int);
        tr.i_q.push_back(sys_.state().i_dq[1]);
        tr.i_q_ref.push_back(iq_ref);
      }
      sys_.simulate(foc_.update(m, CurrentReference{0.0, iq_ref}));
    }
    return tr;
  }
  ContPMSMSystem& system() { return sys_; }

 private:
  ContPMSMSystem sys_;
  CurrentController& foc_;
  SensorModel sens_;
  JointSensors js_;
  JointBenchConfig cfg_;
  std::mt19937 rng_{7};
  std::normal_distribution<double> normal_{0.0, 1.0};
};

}  // namespace gem
