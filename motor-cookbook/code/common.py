"""Shared helpers for the motor cookbook demos: self-checks and the example motor used throughout the book."""
from __future__ import annotations

import sys

import numpy as np

_FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    """Print one claim and whether it held; a failed claim makes the script exit with status 1."""
    print(f"  [{'ok' if ok else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""))
    if not ok:
        _FAILS.append(name)


def done() -> None:
    if _FAILS:
        print(f"FAILED {len(_FAILS)}: {_FAILS}")
        sys.exit(1)
    print("all checks passed")


def header(title: str) -> None:
    print(f"\n== {title} ==")


# The book's example joint motor. Illustrative values of a 48 V brushless robot-joint motor written as its DC
# equivalent (chapter 3 explains the conversion). It is not a real product.
EX = dict(
    K=0.10,      # motor constant, N m/A = V s/rad (SI: Kt = Ke)
    R=0.25,      # terminal resistance, ohm
    L=1.0e-4,    # inductance, H
    Jr=1.0e-4,   # rotor inertia, kg m^2
    V=48.0,      # bus voltage, V
    Imax=40.0,   # peak current, A
    N=10.0,      # gear ratio of the example joint
)


def rk4(f, x, u, dt):
    k1 = f(x, u)
    k2 = f(x + 0.5 * dt * k1, u)
    k3 = f(x + 0.5 * dt * k2, u)
    k4 = f(x + dt * k3, u)
    return x + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)


def rms(x) -> float:
    return float(np.sqrt(np.mean(np.square(x))))
