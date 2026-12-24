# Keeping book and code in step

**The rule:** theory guides the experiment, the experiment corrects the theory. Neither changes alone.

| when | do |
|---|---|
| starting actuator work | read the chapter first; the plan names it |
| an experiment confirms or contradicts a chapter | change the text and its Mirror table in the same commit |
| an actuator mistake is explained | add it to [chapter 21](21-case-studies.md): symptom, belief, test, truth, lesson |
| a number changes | re-run the demo, change the number; never round a memory |
| an idea is only theory | say so ("none yet") |
| a published result is used | reproduce it, or mark it "quoted, not reproduced" |

Check: `python code/run_all.py`. Overall state and open questions: [PROGRESS.md](PROGRESS.md).

## Map

| chapter | code | experiment | state |
|---|---|---|---|
| 2–4 DC motor, datasheets, PWM | – | `code/ch02`–`ch04` | demos only |
| 3, 19 datasheets vs real data | `code/ch03_commercial.py`, `code/ch19_real_drive.py` | 5 commercial sheets; PACE Tytan single drive | model agrees with maxon exactly; Tytan sheet: R line-to-line, 94 rad/s unreachable |
| 5–9 PMSM, FOC, envelope | [`code/motorsim/`](code/motorsim/) | `code/ch05`–`ch09`, `ch17` | in use in motorsim |
| 8 single-motor FOC bench | `motorsim.FOCController`; `src/` (GEM) via `code/ch08_foc_bench.py` | `code/ch08_foc_bench.py` | GEM and motorsim agree; abc-hold effects shown |
| 10 transmissions | `motorsim` armature ($`N^2 J_r`$) | `code/ch10` | demos only |
| 11 friction, SEA | `data/anydrive/sea_params_anydrive_grandtour.json` (an ANYdrive SEA fit) | `code/ch11` | SEA modes 19–27 Hz |
| 12 thermal | – | `code/ch12` | theory ahead of code |
| 13 robot actuators | – | `code/ch13` | illustrative values |
| 14 joint control | `motorsim.pd_torque`; `cpp/` `MitController` | `code/ch14` | in use |
| 17 how much to simulate | `motorsim` levels L0–L3; Isaac `DCMotor` | `code/ch17` | measured on the example joint only |
| 18 C++ prototype and tools | [`code/cpp/`](code/cpp/) (batched prototype); `motorsim` adapters (MuJoCo, Isaac Lab, GEM) | `code/ch18_*` | prototype = motorsim to 3.5e-12 A; headless Isaac API tested, no full Isaac Sim scene |
| 19 identification | `code/ch19_ident.py` | synthetic PACE-style fits | delay–armature trade shown |
| 20 sim-to-real | – | `code/ch20` | demo only |
| 23 FOC simulator accuracy | motorsim, `cpp/` | `code/ch23_accuracy.py`: U8 dyno (fit 24 V, test 36 V), Tytan current-loop chirp | current loop 1 dB; U8 at speed 19 % error held out |
| 23 drive delays | `motorsim.Drive.encoder_delay/current_delay`; `cpp/` `SensorModel` delays | `code/ch23_delays.py` | U8 angle reproduced to 3–4 deg RMS; Tytan load-dependent lag unresolved |
| 24 joint control stack | `cpp/include/gem/joint_control.hpp` | `code/ch24_joint_control.py`, `cpp/tests/test_joint_control.cpp` | all modes match theory; stiff-wall limit shown |
