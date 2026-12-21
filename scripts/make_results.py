"""Run every SIL scenario with every controller and write the results page.

  python3 scripts/make_results.py [BUILD_DIR]

Runs BUILD_DIR/sil_run --scenario all, then writes
  results/summary.csv               (all runs, every metric)
  results/<scenario>_<ctrl>.csv      (1 s time series)
  docs/sil-results.md               (tables + figures, GENERATED)
  docs/img/*.png
Every number on that page comes from this run. Nothing is typed in by hand.
"""
import csv
import datetime
import os
import platform
import subprocess
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
BUILD = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "build")
RES = os.path.join(ROOT, "results")
IMG = os.path.join(ROOT, "docs", "img")

CTRLS = ["pid", "gspid", "lqg", "mpc"]
LABEL = {"pid": "PID", "gspid": "Gain-scheduled PID", "lqg": "LQG", "mpc": "MPC"}
# reference categorical palette, slots 1-4 in fixed order (dataviz skill)
COLOR = {"pid": "#257de0", "gspid": "#f47230", "lqg": "#00b894", "mpc": "#f2a600"}
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"
RANKING = ["urban_hot", "highway_hot", "track_hot", "sp_steps", "fast_charge_hot", "cold_urban"]


def style(ax):
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bbbbbb")
    ax.tick_params(colors=TEXT2, labelsize=9)
    ax.xaxis.label.set_color(TEXT2)
    ax.yaxis.label.set_color(TEXT2)


def load(path):
    with open(path, newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def col(rows, name):
    return [float(r[name]) for r in rows]


def fig_timeseries(scenario, fname, title, t_from=0.0):
    fig, ax = plt.subplots(figsize=(8, 3.6), dpi=130)
    sp = None
    for c in CTRLS:
        rows = [r for r in load(os.path.join(RES, f"{scenario}_{c}.csv")) if float(r["t"]) >= t_from]
        t = [v / 60.0 for v in col(rows, "t")]
        ax.plot(t, col(rows, "T_cell_true"), color=COLOR[c], linewidth=1.6, label=LABEL[c])
        sp = (t, col(rows, "setpoint"))
    ax.plot(sp[0], sp[1], color=TEXT2, linewidth=1.0, linestyle=(0, (4, 3)), label="Setpoint")
    style(ax)
    ax.set_xlabel("time (min)")
    ax.set_ylabel("hottest cell (°C)")
    ax.set_title(title, color=TEXT, fontsize=11, loc="left")
    ax.legend(frameon=False, fontsize=8, ncol=5, loc="upper right")
    fig.text(0.01, 0.01, "Simulated (SIL, C plant model). Not measured on hardware.", fontsize=7, color=TEXT2)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(os.path.join(IMG, fname))
    plt.close(fig)


def fig_rms(summary):
    scen = ["urban_hot", "highway_hot", "track_hot", "sp_steps"]
    fig, ax = plt.subplots(figsize=(8, 3.4), dpi=130)
    w = 0.19
    for i, c in enumerate(CTRLS):
        vals = [float(next(r for r in summary if r["scenario"] == s and r["ctrl"] == c)["rms_after600_K"])
                for s in scen]
        xs = [k + (i - 1.5) * (w + 0.01) for k in range(len(scen))]
        ax.bar(xs, vals, width=w, color=COLOR[c], label=LABEL[c], edgecolor="white", linewidth=1.0)
    ax.set_xticks(range(len(scen)))
    ax.set_xticklabels(scen)
    style(ax)
    ax.set_ylabel("RMS error after 10 min (K)")
    ax.set_title("Hottest-cell RMS error, from 600 s to the end of each run", color=TEXT, fontsize=11, loc="left")
    ax.legend(frameon=False, fontsize=8, ncol=4)
    fig.text(0.01, 0.01, "Simulated (SIL). Lower is better.", fontsize=7, color=TEXT2)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(os.path.join(IMG, "rms_by_controller.png"))
    plt.close(fig)


def fig_fault(scenario, fname, title):
    rows = load(os.path.join(RES, f"{scenario}_lqg.csv"))
    t = [v / 60.0 for v in col(rows, "t")]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 4.6), dpi=130, sharex=True)
    a1.plot(t, col(rows, "T_cell_true"), color=COLOR["pid"], linewidth=1.6)
    style(a1)
    a1.set_ylabel("hottest cell (°C)")
    a1.set_title(title, color=TEXT, fontsize=11, loc="left")
    a2.plot(t, col(rows, "lim_dis_kw"), color=COLOR["pid"], linewidth=1.6, label="discharge limit")
    a2.plot(t, col(rows, "lim_chg_kw"), color=COLOR["gspid"], linewidth=1.6, label="charge limit")
    style(a2)
    a2.set_ylabel("power limit (kW)")
    a2.set_xlabel("time (min)")
    a2.legend(frameon=False, fontsize=8)
    for a in (a1, a2):
        a.axvline(10.0, color=TEXT2, linewidth=0.8, linestyle=(0, (2, 2)))
    a1.text(10.1, a1.get_ylim()[1], " fault injected", va="top", fontsize=8, color=TEXT2)
    fig.text(0.01, 0.01, "Simulated (SIL), LQG controller.", fontsize=7, color=TEXT2)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(os.path.join(IMG, fname))
    plt.close(fig)


MODES = {0: "OFF", 1: "INIT", 2: "NORMAL", 3: "DEGRADED", 4: "SAFE"}


def main():
    os.makedirs(RES, exist_ok=True)
    os.makedirs(IMG, exist_ok=True)
    sil = os.path.join(BUILD, "sil_run")
    out = subprocess.run([sil, "--scenario", "all", "--ctrl", "all", "--outdir", RES], check=True,
                         capture_output=True, text=True).stdout
    summary = load(os.path.join(RES, "summary.csv"))

    fig_timeseries("track_hot", "track_hot.png", "track_hot: hottest cell, 35 °C ambient, laps with 140 kW bursts")
    fig_timeseries("sp_steps", "sp_steps.png", "sp_steps: setpoint steps 30 / 26 °C under track load")
    fig_rms(summary)
    fig_fault("fault_pump", "fault_pump.png", "fault_pump: battery pump fails at 10 min")

    def row(s, c):
        return next(r for r in summary if r["scenario"] == s and r["ctrl"] == c)

    md = ["# SIL results (generated)\n\n",
          f"Generated {datetime.date.today().isoformat()} by `python3 scripts/make_results.py` on "
          f"{platform.system()} {platform.machine()}, Python {platform.python_version()}. "
          "**Every number here is from a software-in-the-loop simulation:** the ECU's C code "
          "(the same code the RTOS builds run) controlling the C plant model through encoded CAN frames. "
          "No hardware, no vehicle, no physical CAN bus. Seed 12345, sensor noise on.\n\n",
          "Metrics use the true hottest-cell temperature of the plant (lumped pack + 1.5 K hot spot), "
          "not the noisy sensor.\n\n",
          "## Controller ranking scenarios\n\n"]
    for s in RANKING:
        md.append(f"### {s}\n\n")
        md.append("| controller | RMS error, whole run (K) | RMS error after 600 s (K) | max cell (°C) | "
                  "time > setpoint + 5 K (s) | thermal-system energy (kWh) | total MV movement (kW) |"
                  + (" time to 80 % SOC (s) |" if s == "fast_charge_hot" else "") + "\n")
        md.append("|---|---|---|---|---|---|---|" + ("---|" if s == "fast_charge_hot" else "") + "\n")
        for c in CTRLS:
            r = row(s, c)
            md.append(f"| {LABEL[c]} | {float(r['rms_K']):.2f} | {float(r['rms_after600_K']):.2f} | "
                      f"{float(r['T_b_max']):.2f} | {float(r['s_over_sp5']):.0f} | {float(r['E_thermal_kWh']):.3f} | "
                      f"{float(r['du_total_kW']):.0f} |"
                      + (f" {float(r['t_soc80_s']):.0f} |" if s == "fast_charge_hot" else "") + "\n")
        md.append("\n")
    md.append("![track_hot](img/track_hot.png)\n\n![sp_steps](img/sp_steps.png)\n\n"
              "![rms](img/rms_by_controller.png)\n\n")

    md.append("## Fault-injection runs (all four controllers)\n\n"
              "| scenario | controller | faults latched | first fault (s) | DEGRADED from (s) | SAFE from (s) | "
              "final mode | max cell (°C) | traction energy refused (kWh) |\n|---|---|---|---|---|---|---|---|---|\n")
    for r in summary:
        if not r["scenario"].startswith("fault_"):
            continue
        def t(v):
            return "-" if float(v) < 0 else f"{float(v):.1f}"
        md.append(f"| {r['scenario']} | {LABEL[r['ctrl']]} | {r['faults']} | {t(r['t_first_fault'])} | "
                  f"{t(r['t_degraded'])} | {t(r['t_safe'])} | {MODES[int(r['final_mode'])]} | "
                  f"{float(r['T_b_max']):.2f} | {float(r['E_deficit_kWh']):.3f} |\n")
    md.append("\nFaults are injected at 600 s. Fault bits: see `src/app/tms_app.h` and "
              "docs/functional-spec.md.\n\n![fault_pump](img/fault_pump.png)\n\n")

    md.append("## Execution time of the 1 s control step on the build host\n\n"
              "Wall-clock time of `tms_app_step_1s` (supervision of inputs, controller, scheduling), measured "
              "inside `sil_run` on the build host, a shared cloud VM. It shows relative cost only; target "
              "timing has to be measured on the target (Pi 4 under QNX: see README).\n\n"
              "| controller | mean (µs) | max over all runs (µs) |\n|---|---|---|\n")
    for c in CTRLS:
        rs = [r for r in summary if r["ctrl"] == c]
        mean = sum(float(r["exec_mean_us"]) for r in rs) / len(rs)
        mx = max(float(r["exec_max_us"]) for r in rs)
        md.append(f"| {LABEL[c]} | {mean:.2f} | {mx:.1f} |\n")
    md.append("\n## Raw console output\n\n```\n" + out + "```\n")
    with open(os.path.join(ROOT, "docs", "sil-results.md"), "w", encoding="utf-8") as fh:
        fh.write("".join(md))
    print(out)
    print("wrote docs/sil-results.md, docs/img/*.png, results/")


if __name__ == "__main__":
    main()
