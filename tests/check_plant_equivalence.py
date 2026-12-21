"""C plant vs Python reference plant on the same open-loop input profile.

Fails if any temperature differs by more than 0.01 K or any other state by
more than 1e-4 relative. Both use RK4 at 0.1 s; differences should be at the
rounding level.  Usage: python3 check_plant_equivalence.py <plant_trace>
"""
import os
import subprocess
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "model"))
import plant  # noqa: E402


def profile(t):
    return {
        "t_amb": 35.0,
        "p_batt": 120000.0 if t < 300 else (-60000.0 if t < 600 else 20000.0),
        "q_cmd": 0.0 if t < 100 else (6500.0 if t < 500 else -3000.0),
        "mdot_b_cmd": 0.05 if t < 200 else 0.25,
        "mdot_m_cmd": 0.1 if t < 400 else 0.3,
        "fan": 0.2 if t < 350 else 0.9,
        "p_loss_m": 9000.0 if t < 300 else 1500.0,
        "v": 30.0 if t < 300 else 10.0,
    }


def main():
    out = subprocess.run([sys.argv[1]], check=True, capture_output=True, text=True).stdout.splitlines()
    c_rows = {}
    for line in out[1:]:
        f = [float(v) for v in line.split(",")]
        c_rows[round(f[0], 1)] = f[1:]
    x = plant.initial_state(30.0, 0.6)
    worst_t = 0.0
    worst_rel = 0.0
    for k in range(0, 9001):
        t = round(k * 0.1, 1)
        if k % 50 == 0:
            c = c_rows[t]
            for i in (0, 1, 4, 5):
                worst_t = max(worst_t, abs(c[i] - x[i]))
            for i in (2, 3, 6, 7):
                worst_rel = max(worst_rel, abs(c[i] - x[i]) / max(abs(x[i]), 1e-3))
        x = plant.rk4_step(x, profile(t), 0.1)
    print(f"max |dT| = {worst_t:.2e} K, max relative error other states = {worst_rel:.2e}")
    ok = worst_t < 0.01 and worst_rel < 1e-4
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
