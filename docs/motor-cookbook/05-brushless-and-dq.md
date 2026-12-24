# 5. Brushless motors: three phases and the dq frame

*Level: intermediate. Needs: chapters 2 and 4. Code: [`code/ch05_dq.py`](code/ch05_dq.py).*

## Three phases

A brushless motor has three windings (phases a, b, c) 120° apart and magnets on the rotor. As the rotor turns, each
phase sees a back-EMF $`e_k = -\omega_e\psi\sin(\theta_e - k\,2\pi/3)`$, with **electrical** angle $`\theta_e = p\,\theta_m`$:
a motor with $`p`$ pole pairs goes through $`p`$ electrical cycles per turn. Torque is $`\sum_k e_k i_k / \omega_m`$.

To make constant torque, the drive must produce three sinusoidal currents locked to the rotor angle. Simulating this
directly means AC signals at $`p\,\omega_m`$, with the rotor angle in every term.

## The dq frame: AC becomes DC

Two transforms (amplitude-invariant form):

- **Clarke** $`abc \to \alpha\beta`$: three balanced phases → two orthogonal axes.
- **Park** $`\alpha\beta \to dq`$: rotate by $`\theta_e`$, so the axes turn with the rotor. **d** points along the magnet
  flux, **q** 90° ahead.

In dq, steady-state currents are constants, and the motor becomes

$$ L_d\frac{di_d}{dt} = v_d - R i_d + \omega_e L_q i_q,\qquad L_q\frac{di_q}{dt} = v_q - R i_q - \omega_e (L_d i_d + \psi), $$
$$ \tau = \tfrac32\,p\,\big(\psi\, i_q + (L_d - L_q)\, i_d i_q\big). $$

These are, term for term, gym-electric-motor's `PermanentMagnetSynchronousMotor` equations (chapter 18 checks them at
1,000 random states). The demo simulates the same surface-magnet motor both ways, abc with the rotor angle and dq: after
50 ms both give 41.322 rad/s and the same dq currents. The dq model is not an approximation; it is the same physics in a
better frame.

Read the equations as a DC motor per axis plus two couplings:
- **$`\omega_e L i`$ cross terms**: at speed, current in one axis induces voltage in the other. FOC cancels them
  (chapter 8).
- **$`\omega_e\psi`$**: the back-EMF, all on the q axis.
- Torque comes from $`i_q`$ (and, if $`L_d \ne L_q`$, from $`i_d i_q`$).

## Surface vs interior magnets

- **Surface PM (SPM)**: $`L_d \approx L_q`$. Torque $`= 1.5\,p\,\psi\,i_q`$; use $`i_d = 0`$. Most robot outrunners.
- **Interior PM (IPM)**: magnets buried, $`L_d < L_q`$. Negative $`i_d`$ adds **reluctance torque**. GEM's default PMSM
  ($`L_d`$ = 0.37 mH, $`L_q`$ = 1.2 mH) at 200 A: $`i_d = 0`$ gives 59.4 N m; the best current angle (37.9°) gives 119.3 N m,
  +101 %. This is **maximum torque per ampere (MTPA)**, chapter 9. Cars use IPM; few robot joints do.

## BLDC six-step vs FOC

A trapezoidal "BLDC" drive energizes two phases at a time using three Hall sensors (six-step commutation). It is
simple and cheap but has torque ripple at each of the six switching points per electrical cycle. **FOC** uses a
fine angle sensor and sinusoidal currents: smooth torque, which robot joints need. A simulator for a robot joint should
assume FOC unless the drive really is six-step.
