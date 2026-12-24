// Test bench: run a CurrentController against a SynchronousMotorSystem<ContB6Bridge> through a sensor model, one
// control period per step, and record a trace.
#pragma once
#include <functional>
#include <vector>

#include "gem/controller.hpp"
#include "gem/sensors.hpp"
#include "gem/system.hpp"

namespace gem {

struct Trace {
  std::vector<double> t, i_d, i_q, i_d_ref, i_q_ref, torque, omega, u_d, u_q;
  std::vector<Duty> duty;
};

class Bench {
 public:
  Bench(ContPMSMSystem system, SensorModel sensors = {}) : sys_(std::move(system)), sens_(sensors) {}

  // ref(t) gives the current reference at the time of each sample
  Trace run(CurrentController& ctrl, const std::function<CurrentReference(double)>& ref, int steps) {
    sys_.reset();
    sens_.reset();
    ctrl.reset();
    Trace tr;
    for (int k = 0; k < steps; ++k) {
      const Measurement m = sens_.sample(sys_);
      const CurrentReference r = ref(m.t);
      const Duty d = ctrl.update(m, r);
      const State& s = sys_.simulate(d);
      tr.t.push_back(s.t);
      tr.i_d.push_back(s.i_dq[0]);
      tr.i_q.push_back(s.i_dq[1]);
      tr.i_d_ref.push_back(r.i_d);
      tr.i_q_ref.push_back(r.i_q);
      tr.torque.push_back(s.torque);
      tr.omega.push_back(s.omega);
      tr.u_d.push_back(s.u_dq[0]);
      tr.u_q.push_back(s.u_dq[1]);
      tr.duty.push_back(d);
    }
    return tr;
  }
  ContPMSMSystem& system() { return sys_; }

 private:
  ContPMSMSystem sys_;
  SensorModel sens_;
};

}  // namespace gem
