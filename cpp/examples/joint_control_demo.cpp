// Example: the control stack of a robot joint on the C++ GEM core.
//   FOC current loop (20 kHz) <- MIT mode / cascade position (1 kHz) <- impedance / compliance / force (1 kHz)
// Prints the joint response of each mode; replace a controller with yours (any gem::JointController).
#include <cstdio>

#include "gem/foc_pi.hpp"
#include "gem/joint_control.hpp"

using namespace gem;

int main() {
  const SynchronousMotor motor{14, 0.17, 6e-5, 6e-5, 0.1 / 21, 1e-4};   // 48 V QDD motor, example values
  const double tau = 50e-6;
  Load::JointParams jp;                    // 9:1 gear, 0.02 kg m^2 link, gravity, friction, a wall at 0.8 rad
  jp.gravity_torque = 2.94; jp.viscous = 0.05; jp.coulomb = 0.2;
  jp.wall = true; jp.q_wall = 0.8; jp.k_wall = 2000;
  jp.external_torque = [](double t) { return (t > 1.0 && t < 1.5) ? 2.0 : 0.0; };   // a push
  SystemConfig cfg;
  cfg.tau = tau; cfg.u_sup = 48; cfg.dead_time_steps = 1; cfg.hold = VoltageHold::Abc;
  SensorModel enc;
  enc.encoder_bits = 14;
  FocPi foc(motor, {1000.0, tau, 1.5});
  auto make = [&] { return JointBench(ContPMSMSystem(motor, ContB6Bridge(tau), Load::robot_joint(jp), cfg), foc, enc); };

  const JointModel model{2.94, 0.05, 0.2, 0.0};
  CascadePositionController cascade({30.0, 1.5, 15.0, 30.0});
  MitController mit;
  ImpedanceController impedance({40.0, 1.5, model});
  CascadePositionController inner({60.0, 2.0, 40.0, 30.0});
  AdmittanceController compliance({0.05, 2.0, 20.0}, inner);
  ForceController force({0.5, 20.0, 1.5, model});

  struct Mode { const char* name; JointController* c; std::function<JointCommand(double)> cmd; };
  Mode modes[] = {
      {"cascade position", &cascade, [](double t) { JointCommand c; c.q = t > 0.1 ? 0.5 : 0; return c; }},
      {"MIT (kp 40, kd 1.5)", &mit, [](double t) { JointCommand c; c.q = t > 0.1 ? 0.5 : 0; c.kp = 40; c.kd = 1.5; return c; }},
      {"impedance (K 40)", &impedance, [](double t) { JointCommand c; c.q = t > 0.1 ? 0.5 : 0; return c; }},
      {"compliance (Ka 20)", &compliance, [](double t) { JointCommand c; c.q = t > 0.1 ? 0.5 : 0; return c; }},
      {"force (3 N m on the wall)", &force, [](double) { JointCommand c; c.tau_contact = 3.0; return c; }},
  };
  std::printf("%-26s %8s %8s %8s %8s   (q in rad at 0.5 s, 1.4 s during a 2 N m push, 2 s; contact torque at 2 s)\n",
              "mode", "q(0.5)", "q(1.4)", "q(2.0)", "contact");
  for (auto& md : modes) {
    auto tr = make().run(*md.c, md.cmd, 2.0);
    auto at = [&](double t) { return tr.q[std::size_t(t / (20 * tau)) - 1]; };
    std::printf("%-26s %8.3f %8.3f %8.3f %8.2f\n", md.name, at(0.5), at(1.4), at(2.0), tr.tau_contact.back());
  }
}
