# Code for the motor cookbook

`chNN_*.py`: one demo per chapter; each prints its numbers and checks its claims (`[ok]` / `[FAIL]`, exit status 1 on
failure). `python run_all.py` runs them all.

`motorsim/`: the reusable joint-drive model (chapters 17–18).

| file | what |
|---|---|
| `params.py` | `PMSM`, `Drive`, `example_qdd()`, `gem_default_pmsm()` |
| `foc.py` | `DqPlant` (dq PMSM equations, as in gym-electric-motor), `FOCDrive` (batched FOC current loop + gear) |
| `control.py` | `pd_torque`, `linear_dc_clip` (Isaac DCMotor), `foc_envelope_clip` (quasi-static FOC limit) |
| `mujoco_adapter.py` | `MujocoFOCJoints`: drives MuJoCo joints via `qfrc_applied`, adds armature |
| `isaac_adapter.py` | `FOCActuatorCfg`, `FOCEnvelopeActuatorCfg`: Isaac Lab actuators |
| `gem_bridge.py` | `GemPlant`: a gym-electric-motor motor object as the plant, without its Gymnasium env |
| `xp.py` | numpy / torch shim |

`cpp/`: gemcpp, a header-only C++ port of GEM's PMSM simulation core (`include/gemcpp/pmsm.hpp`), a C API
(`src/capi.cpp`) and a benchmark; `ch18_cpp.py` builds it (CMake, into `cpp/build/`), checks it and times it.
