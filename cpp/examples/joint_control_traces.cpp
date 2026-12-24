// Writes CSV traces of the joint control modes for plotting (used by the motor cookbook, chapter 24).
// Usage: joint_control_traces OUT_DIR
#include <cmath>
#include <cstdio>
#include <string>

#include "gem/foc_pi.hpp"
#include "gem/joint_control.hpp"

using namespace gem;

static const SynchronousMotor kMotor{14, 0.17, 6e-5, 6e-5, 0.1 / 21, 1e-4};   // 48 V QDD motor (example values)
static constexpr double kTau = 50e-6;

static void write(const std::string& path, const JointTrace& tr) {
  FILE* f = std::fopen(path.c_str(), "w");
  std::fprintf(f, "t,q,dq,q_cmd,tau_cmd,tau_motor,tau_contact,tau_ext,tau_measured,i_q,i_q_ref\n");
  for (std::size_t k = 0; k < tr.t.size(); ++k)
    std::fprintf(f, "%.6f,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g\n", tr.t[k], tr.q[k], tr.dq[k], tr.q_cmd[k],
                 tr.tau_cmd[k], tr.tau_motor[k], tr.tau_contact[k], tr.tau_ext[k], tr.tau_measured[k], tr.i_q[k],
                 tr.i_q_ref[k]);
  std::fclose(f);
}

static JointTrace run(Load::JointParams jp, JointController& c, const std::function<JointCommand(double)>& cmd,
                      double T, int outer_divider = 20, int log_divider = 0, JointSensors js = {}) {
  SystemConfig cfg;
  cfg.tau = kTau; cfg.u_sup = 48; cfg.dead_time_steps = 1; cfg.hold = VoltageHold::Abc;
  SensorModel enc;
  enc.encoder_bits = 14;
  FocPi foc(kMotor, {1000.0, kTau, 1.5});
  JointBenchConfig bc;
  bc.outer_divider = outer_divider;
  bc.log_divider = log_divider;
  JointBench b(ContPMSMSystem(kMotor, ContB6Bridge(kTau), Load::robot_joint(jp), cfg), foc, enc, js, bc);
  return b.run(c, cmd, T);
}

int main(int argc, char** argv) {
  const std::string out = argc > 1 ? argv[1] : ".";
  Load::JointParams base;                       // 9:1 gear, 0.02 kg m^2 link, 2 kg at 0.15 m, friction
  base.gravity_torque = 2.94; base.viscous = 0.05; base.coulomb = 0.2;
  const JointModel model{2.94, 0.05, 0.2, 0.0};

  // 1. position step 0 -> 0.5 rad
  auto step = [](double t) { JointCommand c; c.q = t > 0.1 ? 0.5 : 0.0; c.kp = 40; c.kd = 1.5; return c; };
  { CascadePositionController c({30.0, 1.5, 15.0, 30.0}); write(out + "/step_cascade.csv", run(base, c, step, 0.6, 20, 1)); }
  { MitController c; write(out + "/step_mit.csv", run(base, c, step, 0.6)); }
  { ImpedanceController c({40.0, 1.5, model}); write(out + "/step_impedance.csv", run(base, c, step, 0.6)); }

  // 2. hold 0.5 rad, external push of 2 N m from 1.0 to 1.5 s
  Load::JointParams push = base;
  push.q0 = 0.5;
  push.external_torque = [](double t) { return (t > 1.0 && t < 1.5) ? 2.0 : 0.0; };
  auto hold = [](double) { JointCommand c; c.q = 0.5; c.kp = 40; c.kd = 1.5; return c; };
  { CascadePositionController c({30.0, 1.5, 15.0, 30.0}); write(out + "/push_cascade.csv", run(push, c, hold, 2.0)); }
  { MitController c; write(out + "/push_mit.csv", run(push, c, hold, 2.0)); }
  { ImpedanceController c({40.0, 1.5, model}); write(out + "/push_impedance.csv", run(push, c, hold, 2.0)); }
  { CascadePositionController in({60.0, 2.0, 40.0, 30.0}); AdmittanceController c({0.05, 2.0, 20.0}, in);
    write(out + "/push_compliance.csv", run(push, c, hold, 2.0)); }

  // 3. force control: 5 N m against walls of different stiffness, from free space
  Load::JointParams wall = base;
  wall.q0 = 0.2; wall.wall = true; wall.q_wall = 0.3; wall.d_wall = 2.0;
  auto force = [](double) { JointCommand c; c.tau_contact = 5.0; return c; };
  for (double kw : {500.0, 2000.0, 10000.0}) {
    wall.k_wall = kw;
    ForceController c({0.5, 20.0, 1.5, model});
    write(out + "/force_k" + std::to_string(int(kw)) + ".csv", run(wall, c, force, 1.0));
  }
  wall.k_wall = 10000.0;
  { ForceController c({0.5, 20.0, 0.6, model}); write(out + "/force_k10000_lowdamping_1khz.csv", run(wall, c, force, 1.0)); }
  { ForceController c({0.5, 20.0, 0.6, model}); write(out + "/force_k10000_lowdamping_4khz.csv", run(wall, c, force, 1.0, 5)); }
  wall.k_wall = 2000.0;
  { JointSensors est; est.torque_sensor = false; ForceController c({0.5, 20.0, 1.5, model});
    write(out + "/force_k2000_sensorless.csv", run(wall, c, force, 1.0, 20, 0, est)); }

  // 4. rendered stiffness: external torque ramp 0 -> 4 N m over 4 s
  Load::JointParams ramp;
  ramp.viscous = 0.05;
  ramp.external_torque = [](double t) { return std::min(4.0, t); };
  for (double kp : {20.0, 40.0, 80.0}) {
    MitController c;
    write(out + "/stiffness_mit_kp" + std::to_string(int(kp)) + ".csv",
          run(ramp, c, [kp](double) { JointCommand cc; cc.kp = kp; cc.kd = 1.5; return cc; }, 4.5));
  }
  Load::JointParams gramp = ramp;
  gramp.gravity_torque = 2.94; gramp.q0 = 0.6;
  auto at06 = [](double) { JointCommand c; c.q = 0.6; c.kp = 40; c.kd = 1.5; return c; };
  { MitController c; write(out + "/stiffness_mit_gravity.csv", run(gramp, c, at06, 4.5)); }
  { ImpedanceController c({40.0, 1.5, JointModel{2.94, 0.05, 0, 0}}); write(out + "/stiffness_impedance_gravity.csv", run(gramp, c, at06, 4.5)); }
  std::printf("traces written to %s\n", out.c_str());
}
