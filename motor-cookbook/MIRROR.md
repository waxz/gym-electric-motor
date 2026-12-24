# Keeping book and project in step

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

| chapter | project code | experiment | state |
|---|---|---|---|
| 2–4 DC motor, datasheets, PWM | – | `code/ch02`–`ch04` | demos only |
| 5–9 PMSM, FOC, envelope | [`code/motorsim/`](code/motorsim/) | `code/ch05`–`ch09`, `ch17` | in use in motorsim; not yet on project robots |
| 8 single-motor FOC bench | `motorsim.FOCController`; GEM via `ch08_foc_bench.py` | `code/ch08_foc_bench.py` | GEM and motorsim agree; abc-hold effects shown; no real motor data yet |
| 3, 19 datasheets vs real data | `ch03_commercial.py`, `ch19_real_drive.py` | 5 commercial sheets; PACE Tytan single drive | model agrees with maxon exactly; Tytan sheet: R line-to-line, 94 rad/s unreachable |
| 10 transmissions | `real2sim` armature fits, PACE armature | `code/ch10` | armature in use (PACE, real2sim) |
| 11 friction, SEA | [`real2sim/sea.py`](https://github.com/waxz/robot_world/blob/main/real2sim/sea.py), PACE friction | `code/ch11` reads `sea_params_anydrive_grandtour.json` | in use |
| 12 thermal | – | `code/ch12` | theory ahead of code; no temperature in our data |
| 13 robot actuators | ANYdrive (SEA) via real2sim | `code/ch13` | illustrative values |
| 14 joint control | PD in PACE, `real2sim/actuator.py` IdealPD | `code/ch14` | in use |
| 17 how much to simulate | `motorsim` levels L0–L3; Isaac `DCMotor`; PACE | `code/ch17` | measured on the example joint only, **not on ANYmal** |
| 18 C++ port | [`code/cpp/`](code/cpp/) gemcpp (PMSM, B6 averaged, loads, delay, FOC) | `code/ch18_cpp.py` | = motorsim to 3.5e-12 A, = GEM to 3.3e-4 A; 70 ns per period; no bindings or plugin yet |
| 18 tools | `motorsim` adapters (MuJoCo, Isaac Lab, GEM) | `code/ch18_*` | headless Isaac API tested; **no full Isaac Sim scene yet** |
| 19 identification | `pace_repro/` (robot_world, not published), [`real2sim/ident.py`](https://github.com/waxz/robot_world/blob/main/real2sim/ident.py) | `code/ch19` | in use; delay–armature trade seen in both |
| 23 FOC simulator accuracy | motorsim, GEM fork `cpp/` | `code/ch23_accuracy.py`: U8 dyno (fit 24 V, test 36 V), Tytan current-loop chirp | current loop 1 dB; U8 at speed 19 % error held out, mechanism open |
| 23 drive delays | `motorsim.Drive.encoder_delay/current_delay`; fork `cpp/` `SensorModel` delays | `code/ch23_delays.py` | U8 angle reproduced to 3–4 deg RMS; Tytan load-dependent lag unresolved |
| 24 joint control stack | fork `cpp/include/gem/joint_control.hpp` | `code/ch24_joint_control.py`, `cpp/tests/test_joint_control.cpp` | all modes match theory; stiff-wall limit shown |
| 20 sim-to-real | Isaac LSTM vs PACE comparisons in `pace_repro/` | `code/ch20` | demo only |
