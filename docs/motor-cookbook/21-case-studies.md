# 21. Case studies: what went wrong here

*Level: all. Each case: symptom, what we believed first, the test that settled it, the truth, the lesson. Cases 1–8 come
from this project's actuator work (sources linked); cases 9–13 from writing this book.*

## From the project

**1. Friction units in Isaac Sim 5.0.** *Symptom:* PACE's friction values and Isaac's joint friction might not mean the
same thing. *Belief:* unclear (unitless coefficient or N m?). *Test:* gravity and motor torque off, a knee with 1 kg m²
of armature, watch it slow down. *Truth:* N m; all five friction values agree with the prediction within 0.0001 rad/s;
viscous damping behaves as N m s/rad. *Lesson:* check simulator units with a free-decay test before fitting
(`pace_reproduction_plan.md` (robot_world, not published)).

**2. The sign of the joint bias.** *Symptom:* the released code and the authors' saved ANYmal fit disagree. *Test:* for
all 12 joints the saved bias has the opposite sign to the torque offset (largest difference 0.00025 rad), and replaying
PACE's synthetic data with its true values gives 0.000000° with the right convention, **2.55° with the wrong one**, 1.49°
with the wrong delay type. *Truth:* the saved fit uses `q + bias`, the public code `q - bias`. *Lesson:* a model file is
only meaningful with its conventions; test both signs with known values.

**3. "Applied torque" is not the torque that reached the joint.** *Symptom:* replayed torques did not match. *Truth:*
Isaac Lab's `applied_torque` is taken before PACE's delay; `replay_saved.py` used it and was fixed. *Lesson:* log the
torque at the joint, after every delay, and check it against the equations of motion.

**4. The torque-speed limit that was not there.** *Symptom:* the authors' no-model simulation did not fit our replay.
*Test:* v0.1.2's limit would change 2,116 saved HFE torques by up to 37 N m; the saved torques match the PD formula with
no limit; turning the limit on makes the replay worse (2.87°). *Truth:* the saved simulations ran without it (or saved
torque before it). *Lesson:* reproduce a published actuator configuration from its outputs, not its documentation.

**5. Self-collisions, not actuators.** *Symptom:* "no actuator model" was 2.69° from the authors' simulation. *Test:*
self-collisions off → 0.51°. *Lesson:* before blaming (or crediting) an actuator model, remove the other differences.

**6. Delay and armature trade.** *Symptom:* trajectory fits with free timing pick almost no lag and add armature;
swing angles improve, swing torque gets 13–22 % worse. *Belief:* the bug explained it. *Truth:* the trade is real (also
PACE pilot S: 0.29° with the delay at 1.04 steps instead of 3). *Lesson:* keep an independent check (torque sensor,
step test) and fix what it determines ([`real2sim_report.md`](https://github.com/waxz/robot_world/blob/main/docs/real2sim_report.md), lessons 7 and 9; chapter 19).

**7. A split that trajectories cannot see.** *Symptom:* dead time + filter splits of the same total lag (0 + 8 ms vs
7.5 + 0.5 ms) fit trajectories equally. *Truth:* they change touchdown timing (gate 81 % vs 94 %) and may matter in
closed loop. *Lesson:* an unidentifiable split is a modelling decision; choose it explicitly and test both downstream.

**8. A free gain hides a mass error.** *Symptom:* with $`K_p`$ free, fits put it at 0.97–0.98 of the commanded value.
*Truth:* it can hide leg-mass error. *Lesson:* fix what you know (commanded gains, URDF mass) and let the fit explain the
rest.

## From writing this book

**9. A gym-electric-motor episode that ended at once.** *Symptom:* `Cont-CC-PermExDc-v0` terminated after one step at
50 % duty. *Belief:* 50 % is a moderate command. *Truth:* 30 V across 16 mΩ at standstill is about 1,900 A; GEM ends
the episode on limit violations. *Lesson:* simulators for drives and for robots treat limits differently (terminate vs
saturate); know which you have.

**10. A motor model that "mattered" because of the integrator.** *Symptom:* every motor model was 0.29° from the
reference, the same for all. *Truth:* the reference integrated the mechanics at 20 kHz, the others at 1 kHz; the error
was the integrator. *Lesson:* compare models at the same step; measure the integrator's error separately (chapter 17).

**11. A test that never reached the limit.** *Symptom:* a 10 Hz chirp showed no difference between the linear DC clip and
the FOC envelope. *Truth:* peak speed occurs at zero acceleration in a sinusoid, so high speed and high torque never
coincide; the voltage limit never bound. A fast step bound it 3.7 % of the time and separated the models. *Lesson:*
choose test motions that reach the regime the model is about.

**12. A sign in the three-phase torque.** *Symptom:* the abc and dq simulations of the same motor diverged.
*Truth:* the shaft power is $`+\sum e_k i_k`$; the code had $`-`$. The dq-vs-abc check caught it. *Lesson:* simulate the
same physics two ways when you can.

**13. Saturation strategy is part of the model.** *Symptom:* the FOC drive gave 2 N m less than the analytic envelope near
top speed. *Truth:* scaling the voltage vector turns it away from the optimum; d-axis priority reaches the envelope
exactly. *Lesson:* near the limits, the drive's firmware is part of the plant.

**14. A dynamometer at 0 rad/s that ran at 300.** *Symptom:* the FOC bench gave different step responses for "the same"
standstill test depending on what ran before. *Truth:* gym-electric-motor 3.0.3's `ConstantSpeedLoad` instances share
their initial-state dict (a shallow copy), and `omega_fixed=0` falls back to the leaked value. *Lesson:* when a result
depends on run order, look for shared mutable state; assert the bench's operating point (speed after reset) in the test.

**15. A tuning that only works without delay.** *Symptom:* a 3 kHz current loop looked good on GEM's default
environment (0.8 % overshoot). *Truth:* the default applies each action in the step it was computed from; with the
one-period delay of real firmware it overshoots 88.8 %. *Lesson:* put the real computation delay in every controller
test before trusting a tuning.

**16. A resistance twice too high.** *Symptom:* our dq model replayed the Tytan drive's voltages worse with the
datasheet's 1.04 Ω than with a fit. *Truth:* the fit gives a phase resistance of 0.533 Ω; 1.04 Ω is line to line.
*Lesson:* every resistance and inductance on a datasheet is phase-to-phase until proven otherwise (chapter 3).

**17. A speed limit the motor cannot reach.** *Symptom:* the datasheet and the authors' simulation limit say 94 rad/s
at the motor. *Truth:* the back-EMF constant and the 48 V bus allow 74.5 rad/s; the robot reached 71.4 rad/s while
voltage-saturated. *Lesson:* derive the speed envelope from $`k_t`$, pole pairs and the measured bus voltage
(chapter 19).

## From validating the simulator against real motors (chapters 3, 18, 19, 23)

**18. A dead time that lasted the whole step (a GEM bug).** *Symptom:* while porting gym-electric-motor to C++, its
finite converter kept both transistors off for the entire step after an interlocked switch. *Belief:* fix the
comparison in the converter. *Test:* that change broke 14 existing converter tests, which assume `convert(t)` gets the
**end** of a sub-interval. *Truth:* the physical systems passed the start time; the fix belongs in the six call sites
(fork commit 57d0630). *Lesson:* when a fix breaks tests, find out which side of an interface holds the contract.

**19. A three-line fix that rewrote 2,600 lines.** *Symptom:* `git diff` showed the whole file changed. *Truth:* the file
used CRLF line endings and was read and written in text mode. *Lesson:* edit foreign repositories byte-exactly and
check `git diff --stat` before committing.

**20. Asking for file sizes downloaded 6.7 GB.** *Symptom:* a listing of a partial (blob-less) clone ran for minutes.
*Truth:* `git ls-tree -l` needs every blob to report sizes. *Lesson:* get sizes from the GitHub tree API, then download
only the files needed. Large data goes to disk, not the RAM-backed `/tmp` (30 GB machine).

**21. One core for one motor, a parallel region for nothing.** *Symptom:* the C++ core took 0.8 µs per control period
for a single motor. *Truth:* an OpenMP `parallel for ... if(false)` still opens a region (about 0.5 µs). *Lesson:* skip
the parallel path for small batches (68–82 ns after the fix); measure the single-instance cost separately.

**22. The datasheet model was wrong by more than the torque.** *Symptom:* with datasheet values (Kv 100, 21 pole pairs)
and an ideal FOC drive, the U8Lite KV100 dyno map was predicted with an RMSE of 118 % of the RMS torque. *Truth:* the
motor made no torque above about 1,400 rpm at 24 V, not 2,400; its flux corresponds to Kv 114, not 100; and the drive
turns the current off the torque axis at speed. Robot-actuator datasheets also compute no-load speed as Kv·V/N and mix
$`K_t`$ conventions. *Lesson:* a datasheet is a starting point for identification, never a simulation model.

**23. A good fit with the wrong parameters.** *Symptom:* a model with a fitted current-vector lag (535 µs) fitted the 24 V
map well (0.13 N m) but not 36 V (0.23 N m). *Belief:* the model structure was missing a voltage effect. *Test:* 12
full-drive variants and a free back-EMF model did no better; the raw logs then showed a lag of 0.39 ms **plus**
speed-dependent losses of about 0.12 N m. *Truth:* the fitted lag had absorbed the losses. Restricted to where the lag
was measured (≤ 10 A), measured and fitted lag transfer equally well (0.038 vs 0.039 N m), and the fitted lag moves to
442 µs. *Lesson:* fit on one condition and test on another (here 24 V → 36 V); a parameter that changes when the
fitting range changes is absorbing something else.

**24. A measurement that only works where the signal is large.** *Symptom:* at 30 and 50 A the measured current angles
were offset and unstable. *Truth:* the back-EMF is computed as $`V - (R + j\omega L)I`$; when $`R|I|`$ is comparable to
$`|E|`$, ±30 % in R or L moves the angle by more than 10°. *Lesson:* run a sensitivity test before trusting a derived
quantity; report the robust range (10 A, 300–1,500 rpm) and mark the rest.

**25. Two delays that look like one.** *Symptom:* the U8's current vector lagged by $`\omega_e \times 0.39`$ ms. *Truth:* in
steady state only the difference between the angle delay and the current-sampling delay is visible (they cancel when
equal); a 0.4 ms current-path delay would make a fast current loop unstable (simulated: 83 A for 10 A), so the lag is on
the angle path. *Lesson:* use the transient consequences of a hypothesis to attribute what the steady state cannot.

**26. A delay that depends on the load.** *Symptom:* on the Tytan drive, the drive's own Park angle lagged the logged
encoder by 514 µs with no load and 119 µs with the heaviest mass (correlation −0.93). *Tests:* log timing (r ≤ 0.32),
an acceleration term, a current term, and "motor_pos is the joint encoder rescaled" were each ruled out. *Truth:*
unresolved. *Lesson:* do not force a single delay onto data that refuse it; record the tested hypotheses and ask for
synchronous logging inside the drive.

**27. A loop that settles short of its command.** *Symptom:* a PI current-loop model could not fit the Tytan chirp (215
vs 371 Hz). *Truth:* the measured gain at low frequency is −1 dB: the loop settles at 0.888 of the command, which a PI
with full integral action cannot do. With integral gain and overall gain free, the fit is within 0.97 dB and 6.3°.
*Lesson:* let the data free the structural assumption before blaming the parameters.

**28. A test that could not decide.** *Symptom:* scanning the duty-to-voltage delay, the back-EMF angle scatter fell
monotonically; a torque-balance test against the known inertia left 90 % residual. *Lesson:* when two unknowns trade one
for one, report the family of solutions (encoder delay = 224 µs − d_v, drive delay = 423 µs − d_v) and stop; more
fitting will not identify them.

**29. A replay error that was not the model's.** *Symptom:* replaying the Tytan voltages through the dq model left 30 %
current error. *Tests:* an inverter dead-time term (0.15 V, wrong sign) and the drive's own angle (worse: 4.22 vs 2.56 V
residual) did not help. *Truth:* most likely the log: irregular time stamps (70–2,800 µs) and 2.4 % repeated samples.
*Lesson:* separate model error from measurement error before adding model terms; external logs limit what can be
validated.
