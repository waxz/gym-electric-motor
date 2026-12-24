"""Run every demo; each checks its own claims. Exit status 1 if any check fails.

    python run_all.py                    # numpy + scipy (+ mujoco if installed)
    GEM_PYTHON=/path/python ISAAC_PYTHON=/path/python python run_all.py   # also the GEM and Isaac Lab checks
"""
import glob
import os
import subprocess
import sys
import time

here = os.path.dirname(os.path.abspath(__file__))
special = {"ch18_gem.py": os.environ.get("GEM_PYTHON"), "ch08_foc_bench.py": os.environ.get("GEM_PYTHON"), "ch18_cpp.py": os.environ.get("GEM_PYTHON"), "ch03_plots.py": os.environ.get("GEM_PYTHON"), "ch23_accuracy.py": os.environ.get("GEM_PYTHON"), "ch24_joint_control.py": os.environ.get("GEM_PYTHON"), "ch18_isaac.py": os.environ.get("ISAAC_PYTHON")}
failed, rows = [], []
for path in sorted(glob.glob(os.path.join(here, "ch*.py"))):
    name = os.path.basename(path)
    py = special.get(name) or sys.executable
    t0 = time.perf_counter()
    p = subprocess.run([py, path], cwd=here, capture_output=True, text=True)
    out = p.stdout.strip().splitlines()
    status = "FAIL" if p.returncode else ("skipped" if out and out[-1].startswith("skipped") else "ok")
    rows.append((name, status, time.perf_counter() - t0))
    print(f"{name:26} {status:8} {rows[-1][2]:6.1f} s")
    if p.returncode:
        failed.append(name)
        print(p.stdout[-2000:], p.stderr[-2000:])
print(f"\n{len(rows) - len(failed)}/{len(rows)} demos passed" + (f"; failed: {failed}" if failed else ""))
sys.exit(1 if failed else 0)
