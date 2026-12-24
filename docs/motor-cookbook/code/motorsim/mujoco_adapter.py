"""Run motorsim drives on MuJoCo joints.

The drive's torque goes into data.qfrc_applied (no MJCF actuator is needed, so any model works), and the rotor
inertia N^2 Jr is added to dof_armature once. Joint friction and damping stay MuJoCo's (frictionloss, damping).
Coupling is explicit: the torque for a physics step is computed from the joint speed at its start, which is accurate
while the physics step is much shorter than the mechanical time constant (check: halve the timestep).
"""
from __future__ import annotations

import numpy as np

from .control import pd_torque
from .foc import FOCDrive
from .params import PMSM, Drive


class MujocoFOCJoints:
    def __init__(self, model, joint_names, motor: PMSM, drive: Drive, add_armature=True, plant=None):
        import mujoco
        self.model = model
        ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in joint_names]
        if min(ids) < 0:
            raise ValueError(f"unknown joint in {joint_names}")
        self.dof = np.array([model.jnt_dofadr[j] for j in ids])
        self.qpos = np.array([model.jnt_qposadr[j] for j in ids])
        self.drive = FOCDrive(motor, drive, np.zeros(len(ids)), plant=plant)
        if add_armature:
            model.dof_armature[self.dof] += self.drive.reflected_inertia()

    def torque(self, data, tau_ref):
        """Compute the joint torque for the next mj_step and write it to qfrc_applied."""
        tau = self.drive.step(np.asarray(tau_ref, float), data.qvel[self.dof].copy(), self.model.opt.timestep)
        data.qfrc_applied[self.dof] = tau
        return tau

    def position(self, data, q_ref, kp, kd, qd_ref=0.0, tau_ff=0.0):
        """Joint PD (impedance) at the physics rate, then the drive."""
        q, qd = data.qpos[self.qpos], data.qvel[self.dof]
        return self.torque(data, pd_torque(q_ref, qd_ref, tau_ff, q, qd, kp, kd))
