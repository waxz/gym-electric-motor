# 16. Motor design by scaling

*Level: advanced. Needs: chapters 3 and 5. Code: [`code/ch16_scaling.py`](code/ch16_scaling.py).*

This chapter gives the scaling laws that explain robot motors' shapes. Detailed design needs finite-element analysis
(FEMM, ANSYS Maxwell, JMAG, Motor-CAD) and a textbook (Pyrhönen; Hendershot and Miller).

## Torque from air-gap shear stress

The magnetic field in the air gap pulls the rotor surface tangentially with a shear stress $`\sigma`$ (roughly the product
of flux density and linear current density, $`\sigma \sim B\,A`$). Torque is stress × area × radius:

$$ T = 2\pi r^2 L\,\sigma. $$

Typical continuous values are around 10–40 kPa for permanent-magnet machines depending on cooling (orientation, not
measured here). 20 kPa on a rotor of 4 cm radius and 2 cm length gives 4.02 N m, the example motor's peak.

## Why robot motors are flat

With flux density $`B`$ and slot depth $`h`$ fixed, copper loss for linear current density $`A`$ is
$`\rho\,(A/h)^2\cdot 2\pi r h L`$, and the demo's algebra gives

$$ K_m^2 \propto B^2\, r^3\, L\, h. $$

Doubling the radius multiplies $`K_m`$ by 2.83; doubling the length by only 1.41. At the same copper volume, a short,
wide ("pancake") motor has a better motor constant than a long, thin one. That is why QDD robots use large-diameter
outrunners. The price: a thin rotor ring's inertia grows as $`r^3`$, and the gear multiplies it by $`N^2`$ (chapter 10).

## Pole count

More pole pairs mean thinner back iron (less flux per pole), so a lighter motor for the same torque, but a higher
electrical frequency. At 400 rad/s:

| pole pairs | electrical frequency | PWM periods per electrical cycle at 20 kHz |
|---|---|---|
| 4 | 255 Hz | 78.5 |
| 14 | 891 Hz | 22.4 |
| 21 | 1,337 Hz | 15.0 |

High pole counts raise iron losses (which grow with frequency, roughly $`f^{1.5}`$ by Steinmetz's law), make the angle
sensor's accuracy more important ($`\theta_e = p\theta_m`$ multiplies its errors) and leave few PWM periods per electrical
cycle, which hurts current control at top speed. These are the reasons for higher PWM frequencies and GaN inverters.

## Design levers and their effect on a robot joint

| lever | improves | costs |
|---|---|---|
| larger radius | $`K_m`$, torque | rotor inertia, diameter |
| longer stack | torque, $`K_m`$ (slowly) | mass |
| more turns | lower current for the same torque | higher voltage for the same speed ($`K_m`$ unchanged) |
| more poles | mass, torque density | frequency, iron loss, sensing accuracy |
| better cooling | continuous torque | complexity |
| stronger magnets | $`K_t`$, $`K_m`$ | cost, demagnetization risk when hot |
