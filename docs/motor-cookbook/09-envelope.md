# 9. The torque-speed envelope, MTPA and field weakening

*Level: advanced. Needs: chapters 5, 6 and 8. Code: [`code/ch09_envelope.py`](code/ch09_envelope.py).*

## Two limits

- **Current circle**: $`i_d^2 + i_q^2 \le I_{max}^2`$ (drive and thermal limits).
- **Voltage ellipse**: in steady state, $`v_d = R i_d - \omega_e L_q i_q`$ and $`v_q = R i_q + \omega_e(L_d i_d + \psi)`$
  must satisfy $`v_d^2 + v_q^2 \le V_{max}^2`$, with $`V_{max} = V_{dc}/\sqrt3`$. The ellipse shrinks as speed rises.

The best torque at a given speed is the largest $`\tau`$ over the currents that satisfy both. The demo searches the
current plane on GEM's default interior-PM motor (300 V bus, 240 A).

## MTPA, base speed, field weakening

- **At low speed** only the current circle binds. On this IPM motor the best current angle (MTPA) gives 160.6 N m
  against 71.3 N m with $`i_d = 0`$.
- **Base speed** (300 rad/s here): the voltage ellipse starts to bind.
- **Field weakening**: negative $`i_d`$ reduces $`L_d i_d + \psi`$, the effective flux, so the back-EMF shrinks and the
  motor can go faster. Top speed: 860 rad/s with $`i_d = 0`$, beyond 1,600 rad/s (the end of the search) with field
  weakening.

| speed (rad/s) | MTPA + field weakening | $`i_d = 0`$ | $`i_d = 0`$ with the "$`v_d = 0`$" shortcut |
|---|---|---|---|
| 0 | 160.6 | 71.3 | 71.3 |
| 400 | 126.5 | 31.5 | 71.3 |
| 800 | 65.6 | 6.8 | 71.3 |
| 1000 | 51.2 | 0 | 0 |

## Two common shortcuts and what they miss

1. **"$`v_d = 0`$"**: checking only $`|v_q| \le V_{max}`$ ignores the inductive drop $`\omega_e L_q i_q`$ on the d axis. At
   400 rad/s it allows 71 N m where the true $`i_d = 0`$ limit is 31 N m. This is the point of Tao et al. (RA-L 2026,
   arXiv:2609.13289), who kept $`v_d`$ in their envelope for a 60 V quadruped and report simulated top speed rising from
   9.4 to 12.4 m/s (quoted, not reproduced; the demo reproduces the qualitative effect on another motor).
2. **The R-only DC line** (stall torque from $`V/R`$, no-load speed from $`V/K`$, capped at the current limit): on this
   motor the worst error is 67 N m of 71, at 840 rad/s. The line has no $`\omega_e L i`$ term. Isaac Lab's `DCMotor` is
   this line (chapter 17).

How large the error is depends on $`\omega_e L I/V_{max}`$: large for high-inductance IPM motors (this one), smaller for
low-inductance robot outrunners (chapter 17 measures 6 N m of 36 on the example joint, near top speed only).

## Recipe for a simulator
- Low speed or torque-limited tasks: current limit only.
- Tasks near top speed (sprinting, swing of a fast leg, jumping): the quasi-static envelope with $`v_d`$ kept
  (`motorsim.foc_envelope_clip`), and field weakening if the drive uses it.
- Know the bus voltage under load, and the drive's saturation strategy (chapter 8).
