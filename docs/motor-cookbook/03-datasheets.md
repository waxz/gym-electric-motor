# 3. Datasheets, units and motor constants

*Level: beginner +. Needs: chapter 2. Code: [`code/ch03_datasheet.py`](code/ch03_datasheet.py).*

Most actuator modelling errors are unit errors. This chapter is a checklist.

## Kv, Ke, Kt

- Hobby and drone motors quote **Kv** in rpm/V. Convert: $`K_e = 60/(2\pi K_v)`$ V s/rad. Kv = 95.49 rpm/V gives
  $`K`$ = 0.1.
- For a DC motor in SI units, $`K_t`$ [N m/A] $`= K_e`$ [V s/rad], because $`K_t i \omega = K_e \omega i`$ is the same power.
- **Three-phase motors break this simple equality,** because "current" and "voltage" have several definitions. For a
  sinusoidal PMSM with $`p`$ pole pairs and flux linkage $`\psi`$, the demo computes from synthetic waveforms:

| quantity | value |
|---|---|
| torque | $`1.5\,p\,\psi\,I_{peak}`$ |
| $`K_t`$ per A **peak** phase current | $`1.5\,p\,\psi`$ |
| $`K_t`$ per A **rms** | $`1.5\sqrt2\,p\,\psi`$ |
| $`K_e`$ phase, peak | $`p\,\psi`$ |
| $`K_e`$ line-to-line, rms | $`\sqrt{3/2}\;p\,\psi`$ |
| $`K_t`$ [N m/A rms] / $`K_e`$ [V$`_{LL,rms}`$ s/rad] | $`\sqrt3`$ (checked: 1.73205) |

**Rule:** before using a $`K_t`$, find out *which* current it is per (peak, rms, dq amplitude), and before using a $`K_e`$,
*which* voltage (phase or line, peak or rms). Kv usually means line-to-line peak per rad/s, but not always.

## Consistency check of a datasheet

Datasheets mix conditions. The demo reads a made-up sheet and computes what the numbers imply:

- $`K_t`$ implied by Kv: 0.292 vs the sheet's 0.30. Close enough: conventions match.
- No-load speed from Kv: 1,920 rpm vs 1,900. Normal (friction).
- Stall torque from $`K_t`$, $`R`$ and the bus voltage: 24 N m vs the sheet's 50 N m. **The sheet claims more than the
  bus and the resistance can drive.** Either it was measured at another voltage or the line is wrong.

Always do this before building a model: it takes minutes and catches the errors that cost days.

## Continuous vs peak

- **Continuous torque**: the torque the motor can hold forever without overheating, at a stated ambient temperature
  and mounting (often on an aluminium plate). Set by the thermal model (chapter 12).
- **Peak torque**: limited by the drive's current limit, magnet demagnetization, or magnetic saturation (torque then
  grows less than linearly with current). Peak is available for seconds, not minutes.

## The motor constant $`K_m`$

$`K_m = K_t/\sqrt{R}`$ is torque per square root of copper loss: holding $`\tau`$ costs $`(\tau/K_m)^2`$ watts. Rewinding a
motor with twice the turns doubles $`K_t`$ and quadruples $`R`$, so **$`K_m`$ does not change** (the demo checks: 0.200 both
ways, 400 W for 4 N m). The winding only trades current for voltage. $`K_m`$ is set by the motor's size and design
(chapter 16), and it is the right number to compare motors for legged robots.

## Recipe
1. Write down every constant with its unit and convention.
2. Recompute stall torque and no-load speed from $`K_t`$, $`R`$, $`V`$; compare with the sheet.
3. Compare motors by $`K_m`$, mass and rotor inertia, not by peak torque alone.

## Commercial motors: what their datasheets say and whether our model agrees

*Code: [`code/ch03_commercial.py`](code/ch03_commercial.py). Sheets read 2026-12-24 (sources in the script and
[READING.md](READING.md)).*

**Consistency of each sheet with itself**

| motor | Kt / Ke (from Kv) | no-load speed vs Kv·V/N | other checks |
|---|---|---|---|
| maxon EC 45 flat 70 W, 24 V (651614) | 0.998 (DC convention) | −1.1 % (a real R·I₀ drop) | stall Kt·V/R_pp −0.1 %; J·R/Kt² = 6.35 ms exact; η_max from the DC model 84.6 vs 84.9 % |
| maxon EC 45 flat 70 W, 48 V (651616) | 0.998 | −1.5 % | stall −0.3 %; τ_m exact; η_max 82.5 vs 82.6 % |
| CubeMars AK80-9 KV100 | 1.100 (no standard convention) | −0.1 % | its own Ke (10.5 V/krpm) and Kv (100 rpm/V) disagree by 5 %; Kt·I_peak·N = 21.1 vs 18 N m peak |
| MyActuator RMD-X8 PRO V2 | 0.908 | 0.0 % | nominal power T·n = 166 W, as printed |
| MyActuator RMD-X8 V2 | 0.973 | +0.8 % | nominal power 160 W, as printed |
| Unitree GO-M8010-6 | – (no Kv) | – | Kt·I_max = 25.6 vs 23.7 N m (output side); no R, L or pole pairs published |

- **maxon** sheets are internally exact for the DC model of chapter 2: they are computed from a few constants
  with $`K_t = K_e`$, phase-to-phase $`R`$, and a no-load current.
- **Robot-actuator sheets** compute the no-load speed as exactly $`K_v V/N`$ (no $`RI`$ drop), mix conventions (Kt/Ke
  0.91 and 0.97 from the same vendor), and do not say whether $`K_t`$ is per A peak, rms or DC, nor on which side of
  the gear. Treat their $`K_t`$ as ±10 %.

**Our simulator with datasheet parameters.** With $`K_e`$ from Kv taken as line-to-line peak ($`\psi = K_e/(\sqrt3 p)`$),
phase $`R, L`$ = half the phase-to-phase values, and the SVPWM limit, motorsim's FOC envelope gives no-load speeds of
$`K_v V/N`$ for all five motors (5664/5600, 5666/5580, 534/533, 160/160, 213/215 rpm) and contains every nominal point.
That agreement is partly circular: the sheets' speeds are themselves $`K_v V/N`$.

![Datasheet points against the simulator's torque-speed curve for five commercial motors](figures/datasheets_vs_simulator.png)

*Figure: [`code/ch03_plots.py`](code/ch03_plots.py). Blue: motorsim's full FOC drive (equal to the C++ core in the GEM
repository) at held speeds with datasheet parameters. maxon's plateau sits below its stall torque because maxon's $`K_t`$ is
per DC ampere ($`K_t = K_e`$) while the simulator counts peak phase amperes ($`0.866\,K_e`$). For MyActuator no peak current
is published, so only the voltage limit is drawn.* **No sheet publishes a measured
voltage-limited torque-speed curve**, so the high-speed part of the model is only tested against real data
(chapter 19: the Tytan drive).

### More robot actuators, checked in C++ (2026-12-26)

*Code: the C++ core's `gem/datasheet.hpp` and `examples/datasheet_check.cpp` in the gym-electric-motor fork
([cpp-core](https://waxz.github.io/gym-electric-motor/cpp-core.html)). Sources: RobStride Product Specification
Document 2025-06-26 (RobStride Dynamics, via Seeed Studio); CubeMars AK-series product drawings (2023).*

The same checks on nine more sheets, plus a second test: build the GEM motor from the sheet alone and simulate the
sheet's own operating points (FOC drive, i_d = 0, SVPWM voltage limit).

| actuator (N) | Kt vs Ke | no-load speed vs Ke·V | Kt·I_peak vs T_peak | GEM from the sheet: no-load speed / rated torque |
|---|---|---|---|---|
| RobStride 00 (10) | +6.2 % | +13.4 % | +15.9 % | +11.6 % / +4.4 % |
| RobStride 01 (7.75, 36 V) | +0.9 % | +8.6 % | +16.7 % | +8.1 % / +1.5 % |
| RobStride 02 (7.75) | +0.9 % | +11.3 % | +16.7 % | +11.1 % / +1.5 % |
| RobStride 03 (9) | +7.2 % | +13.8 % | +19.6 % | +14.3 % / +16.3 % |
| RobStride 04 (9) | **+19.8 %** | +11.6 % | +11.4 % | +12.2 % / +20.1 % |
| RobStride 05 (7.75) | +0.9 % | **+23.3 %** | **+32.9 %** | +22.1 % / +0.6 % |
| RobStride 06 (9) | +2.8 % | +3.4 % | +23.2 % | **+3.9 % / +4.0 %** |
| CubeMars AK60-6 V3.0 (6) | −23 % (Ke as peak) / +8 % (as RMS) | – | +0.8 % | – / **−96 %** (rated point unreachable with the stated Kt) |
| CubeMars AK10-9 V3.0 (9) | −14 % / +22 % | – | −13.3 % | – / −14.4 % |

- **Peak torque is not Kt × peak current.** Every RobStride sheet has Kt × I_peak 16–33 % above its peak torque: the
  torque constant falls at high current (iron saturation). A linear motor model overestimates peak torque by that much.
- **Units can be wrong by 1000.** RobStride 00–02 print the back-EMF constant as "0.095 Vrms/rpm". Only 9.5 V per
  1000 *motor* rpm makes it agree with Kt (+1 to +6 %) and with the no-load speed.
- **A sheet can contradict itself.** CubeMars AK60-6 V3.0: the stated electrical time constant is 65 % off L/R, Km
  is 35 % off, and the motor built from the stated Kt cannot reach the stated rated point at 48 V (the flux implied by
  Kt needs more voltage than the sheet's Kv allows).
- **RobStride 06** (the reBot arm's shoulder motor) is the most consistent sheet: GEM built from it alone reproduces
  its no-load speed and rated torque within 4 %.
- 19 of 57 checks across 15 sheets disagree by more than 15 %. The rule of this chapter stands: a datasheet starts an
  identification, it is not a model.
