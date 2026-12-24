"""motorsim: a small, simulator-independent model of a brushless (PMSM/BLDC) robot-joint actuator.

    joint command --(position PD / impedance / torque)--> torque reference
      --> FOC: i_q* = tau*/(N Kt), PI current loops in dq with decoupling, voltage circle Vdc/sqrt(3), 1-period delay
      --> dq PMSM electrical model (integrated at the PWM rate with the rotor speed frozen over one physics step)
      --> gear N, efficiency --> joint torque for the physics engine.

Rotor inertia is mechanical: it belongs in the physics engine as joint armature N^2 Jr (the adapters set it).
The core works on numpy or torch arrays of any batch shape. Adapters: mujoco_adapter, isaac_adapter, gem_bridge.
"""
from .params import PMSM, Drive, example_qdd, gem_default_pmsm
from .foc import FOCController, FOCDrive, DqPlant
from .control import pd_torque, linear_dc_clip, foc_envelope_clip

__all__ = ["FOCController", "PMSM", "Drive", "example_qdd", "gem_default_pmsm", "FOCDrive", "DqPlant", "pd_torque",
           "linear_dc_clip", "foc_envelope_clip"]
