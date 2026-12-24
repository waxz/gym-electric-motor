# 23. How accurate is an FOC simulator, and how to build one

*Level: advanced to PhD. Needs: chapters 3, 8, 9, 17–19. Code: [`code/ch23_accuracy.py`](code/ch23_accuracy.py),
[`code/ch19_real_drive.py`](code/ch19_real_drive.py), [`code/ch03_commercial.py`](code/ch03_commercial.py); the C++
core in the GEM fork (`cpp/`). Literature and data searched 2026-12-24/25.*

## 1. Baselines: what exists to compare against

**Simulators and projects**

| project | what it simulates | validation it reports | role here |
|---|---|---|---|
| gym-electric-motor (GEM), upb-lea | motors, averaged and switching converters, loads; Gymnasium env | none against measurements in the package | reference equations; our C++ core matches it to 1e-9 (chapter 18) |
| motulator, Aalto University (MIT licence, docs 0.31) | IM, SyRM, PMSM incl. **magnetic saturation** and flux maps, two-mass mechanics, converter with **dead time, DPWM, sampling delay**; continuous plant + discrete controller | "almost all control methods … tested on laboratory test benches" (controllers, not plant accuracy) | the most complete open FOC simulator; model for features we lack |
| MuJoCo `dcmotor`, Isaac Lab `DCMotor`/`ActuatorNet` | joint-level DC equivalents and learned actuators | – | robot simulators' actuator layer (chapter 18) |
| Simscape Electrical, PLECS | switching-level drives | vendor-validated components | not open; for power-electronics questions |
| motorsim + gem C++ core (this project) | FOC loop, dq PMSM, abc/dq voltage hold, sensors, gear | this chapter | the simulator evaluated here |

**Measured data and datasheets usable as baselines**

| baseline | content | access | used |
|---|---|---|---|
| PACE single Tytan drive (ETH) | 15 chirp recordings at 10 kHz: dq currents, duty cycles, bus voltage, angle, coil temperature; 1–1250 Hz current-loop chirp | `pace.zip` (local) | chapters 19 and 23 |
| T-motor U8Lite KV100 dyno map (Hsieh, Yeon, Herr, *Actuators* 2023) | torque at held speed × current setpoint (0–50 A), 24 V and 36 V; efficiency, loss, temperature maps; driver Novanta EVEREST XCR-C, 100 kHz PWM, 50 kHz current loop | [github.com/thhsieh/U8-Kv100-Dyno-Data](https://github.com/thhsieh/U8-Kv100-Dyno-Data) (processed data copied to `data/u8_kv100_dyno/`) | this chapter |
| T-motor U8-KV100 + Dephy drive (Lee, Pan, Rouse, IEEE) | measured k_t 0.141 N m/A and back-EMF 0.137 V s/rad (q-axis, 3 % apart), R 186 mΩ and L 138 µH terminal, J 1.21e-4 kg m², Coulomb 9.1 mN m, thermal RC, current-loop bandwidth > 320 Hz | paper (PDF) | R, L for the U8 model |
| commercial datasheets (maxon EC 45 flat, CubeMars AK80-9, MyActuator RMD-X8 / PRO, Unitree GO-M8010-6) | constants and rated points, no measured curves | vendor pages | chapter 3 |
| Brno dual three-phase PMSM (Zenodo 13889418, CC BY 4.0) | 10 kHz dq currents, dq voltage commands, position, speed, 56 load/fault cases, 1.3 GB | open | not used yet (no motor parameters published on the record) |
| LEA Paderborn PMSM datasets (Kaggle: "Electric Motor Temperature", "Identifying the physics behind an electric motor") | dq voltages/currents, speed, torque, temperatures | Kaggle login | not used |
| CREATOR case (PMSM and IM data "for validation and benchmarking of simulation") | – | host not found (ResearchGate refused) | – |

**Related papers on what limits accuracy:** inverter nonlinearity and dead time as an averaged voltage error
(MDPI *Machines*, doi:10.3390/machines14091041); its bias on parameter identification (MDPI *Electronics* 15(12):2722); joint identification of flux maps and inverter (arXiv:2607.25739); flux maps from constant-speed tests for
saturated machines (arXiv:2607.08528); a nonlinear inverter raising current THD by about 21 % over an ideal one
(IEEE 9782438). *Seen in search results; not read in full.*

## 2. Accuracy, level by level

| level | compared with | result | verdict |
|---|---|---|---|
| numerics | GEM (Python) on 7 open-loop scenarios + closed-loop FOC | 1e-13 to 8e-6 relative; 1e-6 A closed loop | exact port |
| datasheet consistency | 5 commercial sheets | maxon internally exact with the DC model; robot-actuator sheets compute no-load speed as Kv·V/N, mix $`K_t`$ conventions (Kt/Ke 0.91–1.10) | sheets are partly circular; conventions ±10 % |
| electrical model, real drive | Tytan: voltages → currents replay | fitted R, L, ψ: $`i_q`$ RMSE 2.03 A on 6.79 A RMS (30 %); datasheet values (R read as line-to-line) 2.26 A | limited by the log, see below |
| current loop, real drive | Tytan 1–1250 Hz chirp | PI + delay model: −3 dB at 369 Hz (measured 371); max error 0.97 dB, 6.3° over 2–1250 Hz; the loop settles at 0.888 of the command | **good** with fitted gains |
| torque-speed envelope, real drive | Tytan: 193,842 operating points | 0 % outside the fitted physics envelope; datasheet speed line 94 rad/s vs physics 74.5 vs measured 71.4 | **good** with fitted R, L, ψ |
| torque-speed map, robot motor | U8Lite KV100 dyno, fit 24 V, test 36 V | datasheet only: RMSE 1.42 N m (118 % of RMS torque); + fitted k_t and drag: 0.39 (33 %); + current-vector lag: 0.23 (19 %); up to 10 A with the **measured** 0.39 ms lag: 0.038 N m (13 %) | datasheet model fails; the cause is the drive's current-vector lag, measured from the raw logs (below) |

![U8Lite KV100 dyno map vs the datasheet-only and fitted models](figures/u8_dyno_vs_models.png)

![Tytan current loop: measured and modelled frequency response](figures/tytan_current_loop_bode.png)

**What the U8 map shows.** With an ideal FOC drive and datasheet values (Kv 100, 21 pole pairs), the simulator
predicts torque up to 2,400 rpm at 24 V and 3,600 rpm at 36 V. The measured torque at 10 A falls almost linearly with
speed and reaches zero near 1,400 rpm (24 V) and 1,600 rpm (36 V), at every current setpoint.

**The raw logs explain it** ([`code/ch23_u8_raw.py`](code/ch23_u8_raw.py); 192 logs of 10, 30 and 50 A at all
speeds, 40 kHz phase currents and line voltages, no rotor angle). At steady speed, the fundamental phasors of current
and voltage give the back-EMF $`E = V - (R + j\omega_e L)I`$ (R, L from Lee et al.), and $`E`$ lies on the q axis, so the
current's angle from the q axis is measured without an encoder. Results:

- **The drive delivers the commanded amplitude** (|I| = 9.6–10.0 A peak for 10 A, 46–50 A for 50 A): the setpoint is
  in peak amperes.
- **The current vector lags the q axis in proportion to electrical speed:** at 10 A the angle is
  $`-2.4^\circ - \omega_e \times 400\,\mu s`$ at 24 V and $`+2.3^\circ - \omega_e \times 385\,\mu s`$ at 36 V, with fit
  residuals of 0.2° and 0.4° over 13 and 16 speeds: a pure time delay of about 0.39 ms, the same on both buses, as from
  a lagging rotor-angle signal in the drive (cause not determined; the drive's current loop runs at 50 kHz).
- **Torque budget at 10 A, 1,000 rpm (24 V):** the full current on the q axis would give 0.71 N m; the lagging current
  gives 0.43 N m electromagnetic (−0.28 N m from the angle); the sensor reads 0.32 N m (−0.12 N m speed-dependent
  losses). The phasor torque agrees with the sensor to a median ratio 0.91 at 300–800 rpm.
- **Back-EMF:** flux 2.31 mWb, an equivalent Kv of 114 rpm/V instead of the nominal 100.
- **Limits of the method:** at 30 and 50 A, $`R|I|`$ is comparable to $`|E|`$, so the angle changes by more than 10° for
  ±30 % in R or L; those angles are not used (open markers below). They run parallel to the 10 A line with an offset,
  as a resistance error would cause.

![Current angle from the q axis against speed, measured from the raw dyno logs](figures/u8_current_angle.png)

With the **measured** lag and flux (only a loss term fitted on 24 V), the model predicts the 36 V map up to 10 A to
0.038 N m (13 % of RMS torque), as well as a model with a fitted lag (0.039 N m, whose lag comes out at 442 µs, near the
measured 390 µs). Above 10 A both models stay at about 20 % error: the high-current angle and saturation are not
measured robustly by this method. A simulator of this robot motor therefore needs the **drive's angle delay**; no motor
datasheet contains it.

**What limits the Tytan replay.** Adding an inverter dead-time voltage term changed nothing (V_dt 0.15 V, wrong sign,
replay 2.18 A). Replacing the encoder angle by the drive's own current-vector angle made the voltage fit worse
(4.22 V vs 2.56 V residual; the two angles differ by 17.5° RMS, mostly noise in the reconstructed angle). The
remaining suspects are in the log: irregular time stamps (70–2,800 µs) and repeated samples, interpolated onto a
10 kHz grid. A dedicated, synchronously sampled test (drive-internal logging at the PWM rate) would separate model
error from log error.

**The verdict.** Our FOC simulator is exact as a numerical model and good where its parameters come from the real
drive (current loop to 1 dB, envelope with 0 % violations). From **datasheet values alone it is not accurate** for
robot motors: Kv, $`K_t`$ and resistance conventions shift predictions by 10–50 %, and the drive's own behaviour at
speed (the U8 case) can halve the torque there. The datasheet is a starting point for parameter identification, not
a substitute for it.

## 2b. Delays in the drive: which ones, and how to model them

*Code: [`code/ch23_delays.py`](code/ch23_delays.py); `motorsim.Drive(encoder_delay=..., current_delay=...)`; in the
GEM fork's C++ core `SensorModel::encoder_delay_steps` / `current_delay_steps`.*

**Where delays sit in a drive, and what each one does**

| delay | effect at steady speed | effect in transients | in our simulators |
|---|---|---|---|
| computation + PWM update (1–1.5 periods) | none: the integrator removes it | limits current-loop bandwidth (chapter 8) | `delay_periods`, `dead_time_steps` |
| rotor angle (encoder read-out, filter, transport): $`\tau_\theta`$ | true current lags the q axis by $`\omega_e\tau_\theta`$: torque falls with speed | adds no loop delay | `encoder_delay` / `encoder_delay_steps` |
| current sampling (ADC timing, filters): $`\tau_i`$ | true current **leads** by $`\omega_e\tau_i`$ | adds delay inside the current loop | `current_delay` / `current_delay_steps` |
| current-loop dynamics | gain at DC (Tytan: 0.888) | bandwidth (Tytan: 369 Hz) | PI gains |
| command / communication | none | delay of the joint response (PACE: about 7.5 ms) | `DelayedPDActuator`, PACE delay |

In steady state the controller's frame is rotated by $`\omega_e(\tau_\theta - \tau_i)`$, so **only the difference of
angle and current delays is visible**, and equal delays cancel. The two differ in transients: a 0.4 ms late current
sample makes a 3 kHz current loop unstable (|i| swings to 83 A for 10 A commanded), a 0.4 ms late encoder does not.

**Measured**

- **U8Lite KV100 on its drive:** a net angle lag of 0.39 ms on both buses. A model with `encoder_delay = 0.39 ms`
  matches the measured current angle to 3.6° RMS (24 V, 300–1,500 rpm) and 2.9° RMS (36 V, 300–1,700 rpm). Because a
  current-path delay of that size would destabilize the drive's fast current loop, the lag is on the **angle path**
  (encoder or angle estimate), not the current path.
- **Tytan drive:** the drive's own Park angle, recovered from its reported dq currents and the logged phase currents,
  lags the logged encoder by 514 µs (no load), 324 (adapter), 206 (low mass), 152 (medium), 119 µs (high mass):
  strongly load-dependent (correlation −0.93), not explained by the log's timing, by acceleration or by current
  (each tested), so **not a single delay**; the encoder log is a separate sensor path (its residual against the joint
  encoder correlates with speed, −0.53). The absolute delays against the true rotor angle could not be identified
  from these logs: an assumed duty-to-voltage delay trades one for one with them, and a torque-balance test against the
  known inertia was too noisy (residual 90 %).

**How to model a drive's delays**
1. Put the **angle delay** in the sensor model (it is what costs torque at speed); identify it from a dyno sweep at
   two speeds or from phase logs (the U8 method needs no encoder).
2. Put the **current-sample delay** and the computation delay inside the loop; identify them from a current-loop
   chirp (gain and phase, chapter 23 section 2).
3. Keep the **command delay** at the joint level (PACE's delay), separate from the drive.
4. Log inside the drive, synchronously, at the PWM rate (angle, currents, duties): with external logs (Tytan) the
   delays are confounded with log timing and cannot all be separated.

## 3. How to implement an FOC simulator

**Architecture** (what motulator, GEM and our core share):

```
discrete controller (your FOC code, at the PWM/sampling rate)
   │ duty cycles, after the computation delay (1 period, or more)
   ▼
inverter model ── averaged (voltage held over a period: in abc as hardware, or in dq as GEM)
   │              ── or switching (carrier comparison / PWM edges) for ripple, ADC timing
   │              + dead time and device drops (voltage error opposite the phase current)
   ▼
continuous plant: dq electrical model ── constant L_d, L_q, ψ, R(T)
   │                                 ── or flux maps ψ_d(i_d,i_q), ψ_q(i_d,i_q) (saturation, cross-saturation)
   │              + mechanics (held speed, load, or a robot simulator through co-simulation)
   ▼
sensor models ── encoder resolution and offset, current offset/gain/noise/quantization, sample timing
```

**Fidelity checklist, in the order the evidence says it matters**

| effect | include when | evidence in this book |
|---|---|---|
| computation delay (≥ 1 period) | always | a 3 kHz loop looks fine without it and rings at 89 % overshoot with it (chapter 8) |
| voltage limit $`V_{dc}/\sqrt3`$ with the real bus voltage and saturation strategy | always near top speed | 2 N m of 36 at the limit depends on the strategy (chapter 17); bus sag 48 → 40.7 V shrinks the Tytan envelope |
| abc voltage hold (real inverter) | $`\omega_e T_s \gtrsim 0.05`$ | without 1.5-period angle advance the example motor brakes at −10.8 N m near top speed (chapter 8) |
| the drive's rotor-angle delay | high pole counts, fast motion | U8: a measured 0.39 ms delay turns the current 53° off the q axis at 1,000 rpm and costs 40 % of the torque (this chapter) |
| current-loop gains and steady-state gain | torque accuracy | Tytan settles at 0.888 of the command |
| magnetic saturation of $`K_t`$ | above ~half peak current | U8: torque per ampere falls from 0.073 (10 A) to 0.063 N m/A (50 A) |
| dead time / device drops | low speed, small currents, sensorless | 2 % of the bus in chapter 4's example; not visible in the Tytan replay |
| sensor offsets and resolution | firmware tests | a 0.2 A offset gives 0.024 N m ripple at the electrical frequency (C++ tests) |
| thermal R(T), magnet flux drift | long runs | 17 % continuous-current error if R(T) is ignored (chapter 12) |
| PWM switching, ripple | power electronics only | averaged = switching mean within 1 % (chapter 4) |

**Calibration order** (cheapest first, each step with its own test):
1. Conventions: pole pairs, which current $`K_t`$ refers to, phase vs line resistance (chapter 3).
2. Back-EMF constant from a spin-down or voltage regression; R and L from the voltage equations (chapter 19).
3. Current-loop gains and delay from a current chirp (this chapter: 1 dB with four parameters).
4. Torque at speed from a dyno sweep at two bus voltages: fit on one, test on the other.
5. Only then: saturation maps, inverter nonlinearity, thermal model, as the residuals demand.

**Validation protocol.** Every simulator claim needs a held-out comparison: another bus voltage (U8), another load or
gain (PACE single drive), or another trajectory. Report errors relative to the signal (RMSE / RMS) and in the
frequency domain for loops (dB and degrees over the band with coherence > 0.8).

## 4. Next steps for this project

0. Done: the angle delay is modelled (`motorsim` and the C++ core) and reproduces the U8 angle within 3–4° RMS.
1. U8 at high current: estimate R at the coil temperature from the logs (or a DC test) so that the 30–50 A angles
   become robust; then the drive's angle delay can be checked over the whole map.
2. Fit the Tytan current loop (step 3 above) into the C++ `FocPi` parameters and run `test_foc` with the identified
   plant; publish both as a validated example in the GEM fork.
3. Add flux-map saturation and an inverter voltage-error model to the C++ core (motulator shows the interfaces).
4. Repeat on a motor we can instrument ourselves, logging synchronously inside the drive.
