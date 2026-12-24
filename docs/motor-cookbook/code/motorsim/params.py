"""Motor and drive parameters (SI units, joint-side quantities say so)."""
from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass
class PMSM:
    p: int          # pole pairs
    Rs: float       # phase resistance, ohm
    Ld: float       # d-axis inductance, H
    Lq: float       # q-axis inductance, H
    psi: float      # magnet flux linkage amplitude, Wb
    Jr: float       # rotor inertia, kg m^2 (motor side)

    @property
    def Kt(self) -> float:
        """Torque per ampere of peak phase current with i_d = 0 (amplitude-invariant dq): 1.5 p psi."""
        return 1.5 * self.p * self.psi


@dataclass
class Drive:
    Vdc: float = 48.0            # bus voltage, V
    Imax: float = 40.0           # current limit, A (peak phase = dq magnitude)
    f_pwm: float = 20e3          # PWM and current-loop rate, Hz
    bw: float = 2 * math.pi * 1000.0   # current-loop bandwidth, rad/s (pole-zero cancellation PI)
    N: float = 9.0               # gear ratio (QDD: 6-10)
    eta: float = 1.0             # gearbox efficiency (applied to the output torque, both directions)
    delay_periods: int = 1       # computation delay, PWM periods (plus 0.5 from PWM averaging, implicit)
    saturation: str = "d_priority"   # voltage limit: "d_priority" (keep v_d, give v_q the rest) or "scale"
    decouple: bool = True        # speed-voltage decoupling feed-forward in the current controller
    hold: str = "dq"             # applied voltage held constant in "dq" (ideal, like GEM) or "abc" (a real inverter)
    angle_comp: float = 1.0      # inverse-Park angle advance, in PWM periods (1.5 compensates a real inverter)
    encoder_delay: float = 0.0   # s: the controller's rotor angle is theta(t - encoder_delay) (sensor, filter, transport)
    current_delay: float = 0.0   # s: the controller's currents are i(t - current_delay) (ADC timing, filters)

    @property
    def Vmax(self) -> float:
        """Largest dq voltage in the linear range of SVPWM: Vdc / sqrt(3) (chapter 6)."""
        return self.Vdc / math.sqrt(3.0)


def example_qdd() -> tuple[PMSM, Drive]:
    """The book's example: a 48 V, 14-pole-pair outrunner with a 9:1 planetary (illustrative, not a product).
    Kt = 0.1 N m/A peak, 36 N m peak at the joint, no-load joint speed ~46 rad/s."""
    return PMSM(p=14, Rs=0.17, Ld=6e-5, Lq=6e-5, psi=0.1 / (1.5 * 14), Jr=1e-4), Drive()


def gem_default_pmsm() -> PMSM:
    """gym-electric-motor 3.0.3's default PermanentMagnetSynchronousMotor (interior magnets, Ld < Lq)."""
    return PMSM(p=3, Rs=18e-3, Ld=0.37e-3, Lq=1.2e-3, psi=66e-3, Jr=0.03883)
