"""Fail if the committed generated files differ from what model/design.py
produces now (someone edited tms_params.py without regenerating).

Numbers are compared with a small tolerance, not as exact text. Different
NumPy/SciPy/BLAS versions round the last printed digit differently, and they
print values that are really zero (round-off such as 4e-15) differently. An
exact text match therefore failed on GitHub's Ubuntu 24.04 runner (NumPy
1.26, SciPy 1.11) although every gain was the same. A real parameter edit
changes values by far more than the tolerance."""
import os
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
FILES = ["src/plant/plant_params_gen.h", "src/ctrl/tms_gains_gen.h", "simulink/tms_params.m"]
REL_TOL = 1e-6    # the files print 9 significant digits
ABS_TOL = 1e-12   # round-off zeros are <= 5e-15; the smallest real gain is ~1e-9
NUM = re.compile(r"(?<![A-Za-z_0-9.])[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?")


def same(text_a, text_b):
    """True if the two files have the same text and the same numbers
    (within REL_TOL / ABS_TOL)."""
    if NUM.sub("#", text_a) != NUM.sub("#", text_b):
        return False
    nums_a = [float(m.group()) for m in NUM.finditer(text_a)]
    nums_b = [float(m.group()) for m in NUM.finditer(text_b)]
    return len(nums_a) == len(nums_b) and all(
        abs(x - y) <= max(REL_TOL * max(abs(x), abs(y)), ABS_TOL)
        for x, y in zip(nums_a, nums_b))


def main():
    with tempfile.TemporaryDirectory() as tmp:
        for d in ("model", "src/plant", "src/ctrl", "simulink", "docs/generated"):
            os.makedirs(os.path.join(tmp, d), exist_ok=True)
        for f in ("model/design.py", "model/tms_params.py", "model/plant.py"):
            shutil.copy(os.path.join(ROOT, f), os.path.join(tmp, f))
        subprocess.run([sys.executable, os.path.join(tmp, "model/design.py")], check=True,
                       capture_output=True)
        bad = []
        for f in FILES:
            with open(os.path.join(ROOT, f), encoding="utf-8") as a, \
                    open(os.path.join(tmp, f), encoding="utf-8") as b:
                if not same(a.read(), b.read()):
                    bad.append(f)
    if bad:
        print("out of date (run python3 model/design.py):", ", ".join(bad))
        return 1
    print("generated files up to date")
    return 0


if __name__ == "__main__":
    sys.exit(main())
