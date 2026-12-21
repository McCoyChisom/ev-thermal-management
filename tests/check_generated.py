"""Fail if the committed generated files differ from what model/design.py
produces now (someone edited tms_params.py without regenerating)."""
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
FILES = ["src/plant/plant_params_gen.h", "src/ctrl/tms_gains_gen.h", "simulink/tms_params.m"]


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
                if a.read() != b.read():
                    bad.append(f)
    if bad:
        print("out of date (run python3 model/design.py):", ", ".join(bad))
        return 1
    print("generated files up to date")
    return 0


if __name__ == "__main__":
    sys.exit(main())
