"""Check the equations inside the Simulink MATLAB Function block without
Simulink: extract the block code and the parameter vector from
simulink/build_tms_plant.m, run them in GNU Octave, and compare the state
derivatives with model/plant.py at 200 random operating points.

This checks the equations and the parameter wiring, not the Simulink model
itself (blocks, lines, solver). Needs octave-cli on PATH; skips otherwise.
"""
import os
import random
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "model"))
import plant  # noqa: E402


def main():
    octave = shutil.which("octave-cli")
    if octave is None:
        print("SKIP: octave-cli not installed")
        return 0
    src = open(os.path.join(ROOT, "simulink", "build_tms_plant.m"), encoding="utf-8").read()
    body = src[src.index("code = strjoin({"):src.index("}, newline);")]
    lines = re.findall(r"^\s*'(.*)'\s*$", body, flags=re.M)
    pvec = re.search(r"pvec = \[(.*?)\]';", src, flags=re.S).group(1).replace("...", " ").replace("\n", " ")
    rng = random.Random(7)
    cases = []
    for _ in range(200):
        x = [rng.uniform(-20, 60), rng.uniform(-10, 60), rng.uniform(-5000, 7000), rng.uniform(0.02, 0.3),
             rng.uniform(0, 180), rng.uniform(-10, 100), rng.uniform(0.02, 0.3), rng.uniform(0.05, 1.0)]
        u = {"q_cmd": rng.uniform(-6000, 8000), "mdot_b_cmd": rng.uniform(0, 0.4),
             "mdot_m_cmd": rng.uniform(0, 0.4), "fan": rng.uniform(0, 1), "p_batt": rng.uniform(-150e3, 160e3),
             "p_loss_m": rng.uniform(0, 15000), "v": rng.uniform(0, 45), "t_amb": rng.uniform(-20, 45)}
        cases.append((x, u))
    with tempfile.TemporaryDirectory() as tmp:
        with open(os.path.join(tmp, "plant_deriv.m"), "w") as fh:
            fh.write("\n".join(lines).replace("%#codegen", "") + "\nend\n")
        order = ["q_cmd", "mdot_b_cmd", "mdot_m_cmd", "fan", "p_batt", "p_loss_m", "v", "t_amb"]
        with open(os.path.join(tmp, "cases.txt"), "w") as fh:
            for x, u in cases:
                fh.write(" ".join(repr(v) for v in x + [u[k] for k in order]) + "\n")
        drv = (f"run('{os.path.join(ROOT, 'simulink', 'tms_params.m')}');\n"
               f"pv = [{pvec}]';\nC = load('cases.txt');\n"
               "for k = 1:rows(C)\n dx = plant_deriv(C(k,1:8)', C(k,9:16)', pv);\n"
               " printf('%.17g ', dx); printf('\\n');\nend\n")
        with open(os.path.join(tmp, "drv.m"), "w") as fh:
            fh.write(drv)
        out = subprocess.run([octave, "--quiet", "--no-gui", "drv.m"], cwd=tmp, check=False,
                             capture_output=True, text=True)
        if out.returncode != 0:
            print(out.stderr)
            return 1
        out = out.stdout.strip().splitlines()
    worst = 0.0
    for (x, u), line in zip(cases, out):
        dm = [float(v) for v in line.split()]
        dp = plant.deriv(x, dict(u, pump_b_failed=False))
        for a, b in zip(dm, dp):
            worst = max(worst, abs(a - b) / max(abs(b), 1e-9))
    print(f"{len(out)} points, worst relative difference {worst:.2e}")
    ok = len(out) == len(cases) and worst < 1e-9
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
