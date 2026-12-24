import os
import subprocess
import sys


def test_foc_test_bench_example():
    path = os.path.join("examples", "foc_test_bench", "foc_test_bench.py")
    result = subprocess.run([sys.executable, path], capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr
