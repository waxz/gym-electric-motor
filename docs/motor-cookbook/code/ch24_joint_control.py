"""Chapter 24: joint control on top of the FOC drive (C++ core in the gym-electric-motor fork, cpp/joint_control.hpp).
Builds and runs cpp/examples/joint_control_traces, checks each mode's defining number from the traces and draws
figures/joint_*.png. Finds the C++ core at $GEM_CPP_DIR or the fork's cpp/ (docs/motor-cookbook/code -> ../../../cpp); skipped if absent."""
import csv
import os
import subprocess
import tempfile

import numpy as np

from common import check, done, header

HERE = os.path.dirname(os.path.abspath(__file__))
CPP = os.environ.get("GEM_CPP_DIR") or next(
    (c for c in (os.path.join(HERE, "..", "..", "..", "cpp"), os.path.join(HERE, "..", "..", "cpp"))
     if os.path.exists(os.path.join(c, "include", "gem", "joint_control.hpp"))), "")
if not os.path.exists(os.path.join(CPP, "include", "gem", "joint_control.hpp")):
    print("skipped: the C++ core with joint_control.hpp was not found (run inside the gym-electric-motor fork or set "
          "GEM_CPP_DIR)")
    raise SystemExit(0)
BUILD = os.path.join(HERE, "cpp_joint_build")
try:
    subprocess.run(["cmake", "-S", CPP, "-B", BUILD, "-DCMAKE_BUILD_TYPE=Release"], check=True, capture_output=True)
    subprocess.run(["cmake", "--build", BUILD, "-j", "4", "--target", "joint_control_traces"], check=True,
                   capture_output=True)
except (OSError, subprocess.CalledProcessError) as e:
    print(f"skipped: could not build the C++ trace program ({e})"); raise SystemExit(0)
OUT = tempfile.mkdtemp(prefix="joint_traces_")
subprocess.run([os.path.join(BUILD, "joint_control_traces"), OUT], check=True, capture_output=True)


def load(name):
    with open(os.path.join(OUT, name + ".csv")) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def at(tr, t):
    return float(np.interp(t, tr["t"], tr["q"]))


def tail(x, frac=0.1):
    n = max(2, int(len(x) * frac))
    return float(np.mean(x[-n:])), float(np.std(x[-n:]))


header("1. position step 0 -> 0.5 rad (gravity 2.94 N m, friction)")
step = {k: load(f"step_{k}") for k in ("cascade", "mit", "impedance")}
for k, tr in step.items():
    print(f"  {k:10}: q at 0.6 s {tr['q'][-1]:.4f} rad (error {(tr['q'][-1]-0.5)*1e3:+6.2f} mrad), "
          f"peak torque {np.abs(tr['tau_cmd']).max():5.1f} N m")
check("cascade (integral) and impedance (gravity compensated) end on target within 2 mrad",
      abs(step["cascade"]["q"][-1] - 0.5) < 2e-3 and abs(step["impedance"]["q"][-1] - 0.5) < 2e-3)
check("MIT mode without compensation sags by g sin(q)/kp (within 15 %)",
      abs((step["mit"]["q"][-1] - 0.5) / (-2.94 * np.sin(0.5) / 40) - 1) < 0.15)
c = step["cascade"]
m = (c["t"] > 0.1) & (c["t"] < 0.13)
lag = np.mean(np.abs(c["i_q"][m] - c["i_q_ref"][m]))
print(f"  inner loop during the step (cascade, logged every 50 us): mean |i_q - i_q*| {lag:.2f} A")

header("2. a 2 N m push from 1.0 to 1.5 s while holding 0.5 rad")
push = {k: load(f"push_{k}") for k in ("cascade", "mit", "impedance", "compliance")}
yields = {k: at(tr, 1.45) - at(tr, 0.95) for k, tr in push.items()}
for k, y in yields.items():
    print(f"  {k:10}: yields {y*1e3:6.1f} mrad during the push")
check("impedance yields tau/K = 2/40 rad, compliance tau/Ka = 2/20 rad (within 10 %), cascade < 5 mrad",
      abs(yields["impedance"] / 0.05 - 1) < 0.1 and abs(yields["compliance"] / 0.1 - 1) < 0.1
      and abs(yields["cascade"]) < 5e-3)

header("3. force control: 5 N m against a wall at 0.3 rad")
force = {k: load(f"force_{k}") for k in ("k500", "k2000", "k10000", "k10000_lowdamping_1khz",
                                          "k10000_lowdamping_4khz", "k2000_sensorless")}
for k, tr in force.items():
    mu, sd = tail(tr["tau_contact"])
    print(f"  {k:24}: contact torque {mu:6.3f} N m (std {sd:.3f})")
check("kd 1.5 holds 5 N m within 0.1 N m on all three walls",
      all(abs(tail(force[k]["tau_contact"])[0] - 5) < 0.1 and tail(force[k]["tau_contact"])[1] < 0.1
          for k in ("k500", "k2000", "k10000")))
check("kd 0.6 chatters on the 10000 N m/rad wall at 1 kHz, not at 4 kHz",
      tail(force["k10000_lowdamping_1khz"]["tau_contact"])[1] > 1 and
      tail(force["k10000_lowdamping_4khz"]["tau_contact"])[1] < 0.1)

header("4. rendered stiffness: deflection under a 0 -> 4 N m ramp")
stiff = {k: load(f"stiffness_{k}") for k in ("mit_kp20", "mit_kp40", "mit_kp80", "mit_gravity", "impedance_gravity")}
for kp in (20, 40, 80):
    tr = stiff[f"mit_kp{kp}"]
    sel = (tr["tau_ext"] > 0.5) & (tr["tau_ext"] < 3.5)
    slope = np.polyfit(tr["tau_ext"][sel], tr["q"][sel], 1)[0]
    print(f"  MIT kp {kp:2d}: {1/slope:6.1f} N m/rad rendered")
    check(f"MIT kp {kp} renders kp within 3 %", abs(1 / slope / kp - 1) < 0.03)

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    print("  (matplotlib not installed: no figures)")
    done(); raise SystemExit(0)
C = {"cascade": "#257de0", "mit": "#f47230", "impedance": "#00b894", "compliance": "#f2a600", "force": "#ee7fac"}
LS = {"cascade": "-", "mit": "--", "impedance": "-.", "compliance": ":"}
INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": AXIS, "axes.labelcolor": INK2, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
                     "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False,
                     "legend.labelcolor": INK2, "axes.titlesize": 10, "axes.titlelocation": "left"})
FIG = os.path.join(HERE, "..", "figures")
names = {"cascade": "cascade position (P -> velocity PI)", "mit": "MIT mode (kp 40, kd 1.5)",
         "impedance": "impedance (K 40, gravity compensated)", "compliance": "compliance (admittance, Ka 20)"}

# figure 1: step
fig, ax = plt.subplots(1, 3, figsize=(12, 3.8))
for k, tr in step.items():
    ax[0].plot(tr["t"], tr["q"], color=C[k], ls=LS[k], lw=1.8, label=names[k])
    ax[1].plot(tr["t"], tr["tau_cmd"], color=C[k], ls=LS[k], lw=1.4)
ax[0].plot(step["mit"]["t"], step["mit"]["q_cmd"], color=INK2, lw=0.8, label="command")
ax[0].set(title="joint angle", xlabel="time (s)", ylabel="q (rad)")
ax[1].set(title="joint torque command (1 kHz)", xlabel="time (s)", ylabel="N m")
z = (c["t"] > 0.095) & (c["t"] < 0.125)
ax[2].plot(c["t"][z] * 1e3, c["i_q_ref"][z], color=INK2, lw=1.2, drawstyle="steps-post", label="i_q* (updated at 1 kHz)")
ax[2].plot(c["t"][z] * 1e3, c["i_q"][z], color=C["cascade"], lw=1.6, label="i_q (FOC loop, 20 kHz)")
ax[2].set(title="inner current loop (cascade)", xlabel="time (ms)", ylabel="A")
ax[0].legend(fontsize=8, loc="lower right")
ax[2].legend(fontsize=8, loc="lower right")
fig.suptitle("Position step 0 -> 0.5 rad on a QDD joint with gravity: three middle-loop controllers", x=0.01,
             ha="left", fontsize=12, color=INK)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "joint_step.png"), dpi=150)
plt.close(fig)

# figure 2: push
fig, ax = plt.subplots(figsize=(7.6, 4.2))
ax.axvspan(1.0, 1.5, color="#f4f4f4", zorder=0)
ax.text(1.25, 0.645, "2 N m push", ha="center", color=INK2, fontsize=8)
for k, tr in push.items():
    ax.plot(tr["t"], tr["q"], color=C[k], ls=LS[k], lw=1.8, label=f"{names[k]}: {yields[k]*1e3:+.0f} mrad")
ax.set(xlim=(0.6, 2.0), ylim=(0.44, 0.66), xlabel="time (s)", ylabel="q (rad)",
       title="Holding 0.5 rad: how each mode yields to a push")
ax.legend(fontsize=8, loc="upper left")
fig.tight_layout()
fig.savefig(os.path.join(FIG, "joint_push.png"), dpi=150)
plt.close(fig)

# figure 3: force
fig, ax = plt.subplots(1, 2, figsize=(12, 3.9))
for k, col, lw in (("k10000", C["mit"], 0.7), ("k2000", C["cascade"], 1.6), ("k500", C["impedance"], 1.8)):
    ax[0].plot(force[k]["t"], force[k]["tau_contact"], color=col, lw=lw, label=f"wall {k[1:]} N m/rad, kd 1.5")
ax[0].plot(force["k2000_sensorless"]["t"], force["k2000_sensorless"]["tau_contact"], color=C["compliance"], ls="--",
           lw=1.6, label="wall 2000, no F/T sensor (current estimate)")
ax[0].axhline(5, color=INK2, lw=0.8)
ax[0].set(title="contact torque: impact bounces, then the force loop settles", xlabel="time (s)", ylabel="N m",
          ylim=(-0.5, 14))
ax[0].legend(fontsize=8, loc="lower right")
ax[1].plot(force["k10000_lowdamping_1khz"]["t"], force["k10000_lowdamping_1khz"]["tau_contact"], color=C["mit"],
           lw=1.0, label="kd 0.6, force loop 1 kHz: chatters")
ax[1].plot(force["k10000_lowdamping_4khz"]["t"], force["k10000_lowdamping_4khz"]["tau_contact"], color=C["cascade"],
           lw=1.8, label="kd 0.6, force loop 4 kHz")
ax[1].axhline(5, color=INK2, lw=0.8)
ax[1].set(title="stiff wall (10000 N m/rad): the sampled force loop's limit", xlabel="time (s)", ylabel="N m")
ax[1].legend(fontsize=8, loc="upper right")
fig.suptitle("Force control: 5 N m on a wall", x=0.01, ha="left", fontsize=12, color=INK)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "joint_force.png"), dpi=150)
plt.close(fig)

# figure 4: stiffness
fig, ax = plt.subplots(1, 2, figsize=(11, 3.9))
for kp, col, ls in ((20, C["impedance"], "-"), (40, C["cascade"], "--"), (80, C["mit"], "-.")):
    tr = stiff[f"mit_kp{kp}"]
    ax[0].plot(tr["tau_ext"], tr["q"], color=col, ls=ls, lw=1.8, label=f"MIT kp {kp}")
    ax[0].plot([0, 4], [0, 4 / kp], color=INK2, lw=0.7, ls=":")
ax[0].set(title="rendered stiffness (dotted: tau / kp)", xlabel="external torque (N m)", ylabel="deflection (rad)")
ax[0].legend(fontsize=8)
for k, col, ls, lab in (("mit_gravity", C["mit"], "--", "MIT kp 40 (no gravity compensation)"),
                        ("impedance_gravity", C["impedance"], "-", "impedance K 40 (gravity compensated)")):
    tr = stiff[k]
    sel = tr["tau_ext"] >= 0.3                       # after the start-up transient
    ax[1].plot(tr["tau_ext"][sel], tr["q"][sel] - 0.6, color=col, ls=ls, lw=1.8, label=lab)
ax[1].axhline(0, color=AXIS, lw=0.8)
ax[1].set(title="at q* = 0.6 rad with gravity", xlabel="external torque (N m)", ylabel="q - q* (rad)")
ax[1].legend(fontsize=8)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "joint_stiffness.png"), dpi=150)
plt.close(fig)
print("  wrote figures/joint_step.png, joint_push.png, joint_force.png, joint_stiffness.png")
done()
