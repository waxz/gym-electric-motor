"""motorsim as an Isaac Lab actuator: drop-in for IdealPDActuator / DCMotor in an ArticulationCfg.

    actuators={"legs": FOCActuatorCfg(joint_names_expr=[".*"], stiffness=40.0, damping=1.0,
                                      sim_dt=0.005, armature=N**2 * Jr, ...)}

compute() is called by Isaac Lab once per physics step with batched (num_envs, num_joints) tensors. The PD law runs
there (stiffness = damping = 0 gives torque control), then the FOC drive on the GPU. Set the joint armature to
N^2 Jr (the cfg's `armature`), because the rotor inertia is mechanical.
"""
from __future__ import annotations

from dataclasses import MISSING

import torch
from isaaclab.actuators import IdealPDActuator, IdealPDActuatorCfg
from isaaclab.utils import configclass

from .foc import FOCDrive
from .params import PMSM, Drive


class FOCActuator(IdealPDActuator):
    cfg: "FOCActuatorCfg"

    def __init__(self, cfg: "FOCActuatorCfg", *args, **kwargs):
        super().__init__(cfg, *args, **kwargs)
        c = cfg
        self.motor = PMSM(p=c.pole_pairs, Rs=c.Rs, Ld=c.Ld, Lq=c.Lq, psi=c.psi, Jr=c.Jr)
        self.drv = Drive(Vdc=c.Vdc, Imax=c.Imax, f_pwm=c.f_pwm, bw=c.current_bw, N=c.gear_ratio, eta=c.efficiency,
                         delay_periods=c.delay_periods)
        like = torch.zeros(self._num_envs, self.num_joints, device=self._device, dtype=torch.float32)
        self.drive = FOCDrive(self.motor, self.drv, like)

    def reset(self, env_ids):
        mask = torch.zeros(self._num_envs, 1, dtype=torch.bool, device=self._device)
        mask[env_ids] = True
        self.drive.reset(mask)

    def compute(self, control_action, joint_pos, joint_vel):
        tau_ref = (self.stiffness * (control_action.joint_positions - joint_pos)
                   + self.damping * (control_action.joint_velocities - joint_vel) + control_action.joint_efforts)
        self.computed_effort = tau_ref
        self.applied_effort = self.drive.step(tau_ref, joint_vel, self.cfg.sim_dt)
        control_action.joint_efforts = self.applied_effort
        control_action.joint_positions = None
        control_action.joint_velocities = None
        return control_action


@configclass
class FOCActuatorCfg(IdealPDActuatorCfg):
    class_type: type = FOCActuator
    sim_dt: float = MISSING          # physics step, s (Isaac Lab does not pass it to actuators)
    pole_pairs: int = 14
    Rs: float = 0.17
    Ld: float = 6e-5
    Lq: float = 6e-5
    psi: float = 0.1 / 21
    Jr: float = 1e-4
    Vdc: float = 48.0
    Imax: float = 40.0
    f_pwm: float = 20e3
    current_bw: float = 6283.0
    gear_ratio: float = 9.0
    efficiency: float = 1.0
    delay_periods: int = 1


class FOCEnvelopeActuator(IdealPDActuator):
    """Quasi-static FOC envelope (chapter 17, level L2b): the PD torque clipped to the i_d = 0 voltage-and-current
    limit at the present speed. No current dynamics; as cheap as DCMotor, closer to the full drive near the limit."""
    cfg: "FOCEnvelopeActuatorCfg"

    def __init__(self, cfg, *args, **kwargs):
        super().__init__(cfg, *args, **kwargs)
        c = cfg
        self.motor = PMSM(p=c.pole_pairs, Rs=c.Rs, Ld=c.Ld, Lq=c.Lq, psi=c.psi, Jr=c.Jr)
        self.drv = Drive(Vdc=c.Vdc, Imax=c.Imax, N=c.gear_ratio, eta=c.efficiency)

    def reset(self, env_ids):
        pass

    def compute(self, control_action, joint_pos, joint_vel):
        from .control import foc_envelope_clip
        tau_ref = (self.stiffness * (control_action.joint_positions - joint_pos)
                   + self.damping * (control_action.joint_velocities - joint_vel) + control_action.joint_efforts)
        self.computed_effort = tau_ref
        self.applied_effort = foc_envelope_clip(tau_ref, joint_vel, self.motor, self.drv)
        control_action.joint_efforts = self.applied_effort
        control_action.joint_positions = None
        control_action.joint_velocities = None
        return control_action


@configclass
class FOCEnvelopeActuatorCfg(IdealPDActuatorCfg):
    class_type: type = FOCEnvelopeActuator
    pole_pairs: int = 14
    Rs: float = 0.17
    Ld: float = 6e-5
    Lq: float = 6e-5
    psi: float = 0.1 / 21
    Jr: float = 1e-4
    Vdc: float = 48.0
    Imax: float = 40.0
    gear_ratio: float = 9.0
    efficiency: float = 1.0
