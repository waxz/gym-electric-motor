"""Use gym-electric-motor's motor classes as the dq plant, without its Gymnasium environment.

GEM's package import pulls in gymnasium (gym_electric_motor/__init__.py), so gymnasium must be installed, but the
environment, reference generators, rewards and solvers are not used: only the motor object's electrical_ode() and
torque(). Single instance, numpy, float64: for validating motorsim and for co-simulation, not for 4096 environments.
"""
from __future__ import annotations

import numpy as np


class GemPlant:
    """Wraps a GEM synchronous motor (PMSM, SynRM, ...) in motorsim's DqPlant interface. numpy only; a batch is
    looped over element by element (GEM motors are single-instance)."""

    def __init__(self, gem_motor):
        self.g = gem_motor

    def derivative(self, i_d, i_q, u_d, u_q, w_m):
        i_d, i_q, u_d, u_q, w_m = np.broadcast_arrays(*(np.asarray(v, float) for v in (i_d, i_q, u_d, u_q, w_m)))
        out_d, out_q = np.empty(i_d.shape), np.empty(i_d.shape)
        for k in np.ndindex(i_d.shape):
            dx = self.g.electrical_ode(np.array([i_d[k], i_q[k], 0.0]), np.array([u_d[k], u_q[k]]), float(w_m[k]))
            out_d[k], out_q[k] = dx[0], dx[1]
        return out_d, out_q

    def torque(self, i_d, i_q):
        i_d, i_q = np.broadcast_arrays(np.asarray(i_d, float), np.asarray(i_q, float))
        out = np.empty(i_d.shape)
        for k in np.ndindex(i_d.shape):
            out[k] = self.g.torque(np.array([i_d[k], i_q[k], 0.0]))
        return out


def pmsm_from_gem(gem_motor):
    """motorsim PMSM parameters from a GEM motor's parameter dict."""
    from .params import PMSM
    mp = gem_motor.motor_parameter
    return PMSM(p=int(mp["p"]), Rs=mp["r_s"], Ld=mp["l_d"], Lq=mp["l_q"], psi=mp["psi_p"], Jr=mp["j_rotor"])
