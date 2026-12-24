"""Chapter 18: gemcpp, a C++ port of GEM's PMSM core (code/cpp/), checked against motorsim (all modes) and against
gym-electric-motor itself (dq hold, one-step dead time), and timed. Builds code/cpp with CMake if needed.
Run with GEM_PYTHON for the GEM comparison; without GEM that part is skipped."""
import ctypes
import os
import subprocess
import time
import warnings
from dataclasses import replace

import numpy as np

from common import check, done, header

warnings.filterwarnings("ignore")
here = os.path.dirname(os.path.abspath(__file__))
build = os.environ.get("GEMCPP_BUILD", os.path.join(here, "cpp", "build"))
lib_path = os.path.join(build, "libgemcpp_c.so")
if not os.path.exists(lib_path):
    try:
        subprocess.run(["cmake", "-S", os.path.join(here, "cpp"), "-B", build, "-DCMAKE_BUILD_TYPE=Release"],
                       check=True, capture_output=True)
        subprocess.run(["cmake", "--build", build, "-j", "8"], check=True, capture_output=True)
    except (OSError, subprocess.CalledProcessError) as e:
        print(f"skipped: could not build code/cpp ({e})"); raise SystemExit(0)
lib = ctypes.CDLL(lib_path)
P = ctypes.POINTER(ctypes.c_double)
lib.gemcpp_create.restype = ctypes.c_void_p
lib.gemcpp_create.argtypes = [ctypes.c_int, P, P, P]
lib.gemcpp_set_omega.argtypes = [ctypes.c_void_p, P]
lib.gemcpp_run.argtypes = [ctypes.c_void_p, P, ctypes.c_int, P, P]
lib.gemcpp_destroy.argtypes = [ctypes.c_void_p]


def ptr(a):
    return a.ctypes.data_as(P)


from motorsim import FOCDrive, example_qdd  # noqa: E402

m, d0 = example_qdd()
d0 = replace(d0, N=1.0)
Ts = 1 / d0.f_pwm


def run_cpp(w, iq, steps, settle=200, hold_abc=0, comp=1.0, n=1):
    mp = np.array([m.p, m.Rs, m.Ld, m.Lq, m.psi, m.Jr])
    dp = np.array([d0.Vdc, d0.Imax, d0.f_pwm, d0.bw, hold_abc, comp, 1, 1, 1], float)
    h = lib.gemcpp_create(n, ptr(mp), ptr(dp), ptr(np.zeros(5)))
    lib.gemcpp_set_omega(h, ptr(np.full(n, w)))
    lib.gemcpp_run(h, ptr(np.zeros(n)), settle, None, None)
    od, oq = np.zeros((steps, n)), np.zeros((steps, n))
    lib.gemcpp_run(h, ptr(np.full(n, iq)), steps, ptr(od), ptr(oq))
    lib.gemcpp_destroy(h)
    return np.stack([od[:, 0], oq[:, 0]], 1)


def run_ms(w, iq, steps, settle=200, hold="dq", comp=1.0):
    drv = FOCDrive(m, replace(d0, hold=hold, angle_comp=comp), np.float64(0.0))
    for _ in range(settle):
        drv.step(np.float64(0.0), np.float64(w), Ts)
    out = []
    for _ in range(steps):
        drv.step(np.float64(iq * m.Kt), np.float64(w), Ts)
        out.append((float(drv.i_d), float(drv.i_q)))
    return np.array(out)


header("1. C++ = motorsim (same algorithm, both inverter models)")
worst = 0.0
for hold, ha in (("dq", 0), ("abc", 1)):
    for comp in (1.0, 1.5, 0.0):
        for w in (0.0, 300.0, 390.0):
            e = np.abs(run_cpp(w, 30.0, 200, hold_abc=ha, comp=comp) - run_ms(w, 30.0, 200, hold=hold, comp=comp)).max()
            worst = max(worst, e)
print(f"  18 cases (2 hold modes x 3 angle advances x 3 speeds), 200 periods each: max |C++ - motorsim| = {worst:.1e} A")
check("C++ reproduces motorsim to rounding error", worst < 1e-9)

header("2. C++ against gym-electric-motor (GEM 3.0.3: dq hold, DeadTimeProcessor(1))")
try:
    import ch08_foc_bench as bench
    have_gem = bench.HAVE_GEM
except ImportError:
    have_gem = False
if have_gem:
    worst = 0.0
    for w in (0.0, 300.0):
        g, _ = bench.run_gem(w, settle=200)
        c = run_cpp(w, bench.iq_step, len(g))
        worst = max(worst, np.abs(g - c).max())
        print(f"  {w:5.0f} rad/s: max |GEM - C++| = {np.abs(g - c).max():.2e} A")
    check("C++ agrees with GEM within 1e-3 A (GEM integrates with scipy's adaptive solver)", worst < 1e-3)
else:
    print("  skipped: gym-electric-motor not installed (set GEM_PYTHON)")

header("3. cost per control period")
n_ms = 2000
t0 = time.perf_counter(); run_ms(300.0, 20.0, n_ms, settle=0); t_ms = (time.perf_counter() - t0) / n_ms
mp = np.array([m.p, m.Rs, m.Ld, m.Lq, m.psi, m.Jr])
dp = np.array([d0.Vdc, d0.Imax, d0.f_pwm, d0.bw, 0, 1.0, 1, 1, 1], float)
h = lib.gemcpp_create(1, ptr(mp), ptr(dp), ptr(np.zeros(5)))
lib.gemcpp_set_omega(h, ptr(np.array([300.0])))
steps = 1_000_000
t0 = time.perf_counter(); lib.gemcpp_run(h, ptr(np.array([20.0])), steps, None, None); t_cpp = (time.perf_counter() - t0) / steps
lib.gemcpp_destroy(h)
nb = 4096 * 12
h = lib.gemcpp_create(nb, ptr(mp), ptr(dp), ptr(np.zeros(5)))
lib.gemcpp_set_omega(h, ptr(np.full(nb, 300.0)))
t0 = time.perf_counter(); lib.gemcpp_run(h, ptr(np.full(nb, 20.0)), 100, None, None); t_b = (time.perf_counter() - t0) / 100
lib.gemcpp_destroy(h)
print(f"  one motor: motorsim (numpy) {t_ms*1e6:.1f} us, C++ {t_cpp*1e9:.0f} ns per period "
      f"({t_ms/t_cpp:.0f}x); GEM (measured in chapter 8) about 190 us")
print(f"  4096 x 12 motors, {os.environ.get('OMP_NUM_THREADS', 'all')} threads: {t_b*1e3:.2f} ms per period -> "
      f"{t_b*100*1e3:.0f} ms per 5 ms physics step (100 periods)")
check("C++ is at least 100x faster than motorsim for one motor", t_ms / t_cpp > 100)
done()
