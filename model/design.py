"""Controller design: linearise the battery loop, tune PID / gain-scheduled
PID, design LQG (LQR + steady-state Kalman filter) and the condensed MPC.

Writes the generated headers listed in tms_params.py, plus
docs/generated/design-report.md with the numbers used.

Run:  python3 model/design.py
"""
import math
import os
import sys

import numpy as np
from scipy.linalg import expm, solve_discrete_are

sys.path.insert(0, os.path.dirname(__file__))
from tms_params import CONTROL as C, DERATE as D, PLANT as P, SENSORS as S  # noqa: E402
from plant import ua_flow  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

# Operating point for linearisation: hot driving, 35 degC ambient, cells at 30.
T_B_OP = 30.0


def battery_model(mdot):
    """Continuous model, states [T_b, T_cb, Q_act], input Q_cmd (W, +cool),
    disturbances [d_b, d_c] (W into battery node, W into coolant node)."""
    ua = ua_flow(P["UA_B_WALL"], P["H0_B"], mdot)
    cb, cc, tau = P["C_BATT"], P["C_COOL_B"], P["TAU_THERMAL_ACT"]
    a = np.array([
        [-(ua + P["UA_PACK_AMB"]) / cb, ua / cb, 0.0],
        [ua / cc, -(ua + P["UA_COOL_B_AMB"]) / cc, -1.0 / cc],
        [0.0, 0.0, -1.0 / tau],
    ])
    b = np.array([[0.0], [0.0], [1.0 / tau]])
    e = np.array([[1.0 / cb, 0.0], [0.0, 1.0 / cc], [0.0, 0.0]])
    return a, b, e, ua


def c2d(a, b, ts):
    n, m = a.shape[0], b.shape[1]
    big = np.zeros((n + m, n + m))
    big[:n, :n] = a
    big[:n, n:] = b
    ebig = expm(big * ts)
    return ebig[:n, :n], ebig[:n, n:]


def augmented(mdot, ts):
    """Discrete augmented model, states [T_b, T_cb, Q_act, d_b, d_c]."""
    a, b, e, _ = battery_model(mdot)
    aa = np.zeros((5, 5))
    aa[:3, :3] = a
    aa[:3, 3:] = e
    ba = np.zeros((5, 1))
    ba[:3] = b
    ad, bd = c2d(aa, ba, ts)
    cy = np.zeros((2, 5))
    cy[0, 0] = 1.0
    cy[1, 1] = 1.0
    return ad, bd, cy


def fopdt_from_step(mdot):
    """Fit gain / time constant / delay to the unit step of Q_cmd -> T_b."""
    a, b, _, _ = battery_model(mdot)
    k = float((-np.array([[1, 0, 0]]) @ np.linalg.solve(a, b))[0, 0])  # K/W
    dt = 1.0
    ad, bd = c2d(a, b, dt)
    x = np.zeros((3, 1))
    ys = []
    for _ in range(40000):
        x = ad @ x + bd
        ys.append(float(x[0, 0]))
    ys = np.array(ys) / k
    t28 = (np.argmax(ys >= 0.283) + 1) * dt
    t63 = (np.argmax(ys >= 0.632) + 1) * dt
    tau = 1.5 * (t63 - t28)
    theta = max(t63 - tau, 0.0)
    return k, tau, theta


def simc_pid(k, tau, theta):
    """SIMC rules for an integrating process.

    The pack's time constant (hours, set by the small ambient leakage) is so
    long next to the control horizon that the loop behaves as an integrator
    with slope k' = K / tau, plus the cold-plate / actuator lag seen as theta.
    SIMC (Skogestad 2003) for an integrating process with tau_c = theta:
        Kc = 1 / (k' (tau_c + theta)),  Ti = 4 (tau_c + theta).
    theta shrinks as pump flow rises, so the scheduled gains do change."""
    kp = abs(k) / tau
    tau_c = theta
    kc = 1.0 / (kp * (tau_c + theta))
    ti = 4.0 * (tau_c + theta)
    return kc, ti, 0.0


def dlqr(a, b, q, r):
    p = solve_discrete_are(a, b, q, r)
    return np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)


def kalman(a, c, qn, rn):
    p = solve_discrete_are(a.T, c.T, qn, rn)
    s = c @ p @ c.T + rn
    return p @ c.T @ np.linalg.inv(s)  # predictor-form gain on the prior


def target_matrix(mdot):
    """Steady state: A xs + B us + E d = 0 and T_b = r.
    Returns M (4x4) with [xs; us] = M @ [-(E d); r]."""
    a, b, _, _ = battery_model(mdot)
    top = np.hstack([a, b])
    bot = np.array([[1.0, 0.0, 0.0, 0.0]])
    return np.linalg.inv(np.vstack([top, bot]))


def mpc_matrices(mdot):
    ts, n = C["MPC_TS"], C["MPC_N"]
    ad, bd, _ = augmented(mdot, ts)
    c = np.zeros((1, 5))
    c[0, 0] = 1.0
    phi = np.zeros((n, 5))
    gam = np.zeros((n, n))
    ak = np.eye(5)
    for i in range(n):
        ak = ad @ ak  # A^(i+1)
        phi[i] = (c @ ak)[0]
    for i in range(n):  # row = predicted step i+1
        for j in range(i + 1):
            gam[i, j] = float((c @ np.linalg.matrix_power(ad, i - j) @ bd)[0, 0])
    q, ru, rdu = C["Q_TB"], C["R_U"], C["R_DU"]
    dmat = np.eye(n) - np.eye(n, k=-1)
    # Terminal cost (x_N - xs)' P (x_N - xs) on the plant states, with P from
    # the DARE of the same stage cost: the unconstrained MPC then equals the
    # infinite-horizon LQR, and constraints are what makes it different.
    a3, b3 = ad[:3, :3], bd[:3]
    p_term = solve_discrete_are(a3, b3, np.diag([q, 1e-4, 1e-9]), np.array([[ru]]))
    phi_n = np.linalg.matrix_power(ad, n)[:3, :]
    gam_n = np.zeros((3, n))
    for j in range(n):
        gam_n[:, j] = (np.linalg.matrix_power(ad, n - 1 - j) @ bd)[:3, 0]
    h = 2.0 * (q * gam.T @ gam + ru * np.eye(n) + rdu * dmat.T @ dmat + gam_n.T @ p_term @ gam_n)
    f_x = 2.0 * q * gam.T @ phi + 2.0 * gam_n.T @ p_term @ phi_n
    f_xs = -2.0 * gam_n.T @ p_term
    f_r = -2.0 * q * gam.T @ np.ones(n)
    f_us = -2.0 * ru * np.ones(n)
    f_up = np.zeros(n)
    f_up[0] = -2.0 * rdu
    lmax = float(np.max(np.linalg.eigvalsh(h)))
    lmin = float(np.min(np.linalg.eigvalsh(h)))
    return h, f_x, f_r, f_us, f_up, f_xs, lmax, lmin


# ----------------------------------------------------------------- emitters
def fl(v, digits=9):
    """C float literal that always has a decimal point or exponent."""
    t = f"{float(v):.{digits}g}"
    if not any(ch in t for ch in ".eEn"):
        t += ".0"
    return t + "f"


def c_arr(name, arr, ctype="float"):
    arr = np.atleast_1d(np.asarray(arr, dtype=float))
    dims = "".join(f"[{d}]" for d in arr.shape)
    flat = arr.reshape(-1)
    body = ", ".join(fl(v) for v in flat)
    if arr.ndim == 2:
        rows = []
        for r in arr:
            rows.append("{" + ", ".join(fl(v) for v in r) + "}")
        body = ",\n    ".join(rows)
        return f"static const {ctype} {name}{dims} = {{\n    {body}\n}};\n"
    return f"static const {ctype} {name}{dims} = {{{body}}};\n"


def write(path, text):
    full = os.path.join(ROOT, path)
    os.makedirs(os.path.dirname(full), exist_ok=True)
    with open(full, "w", encoding="utf-8") as fh:
        fh.write(text)
    print("wrote", path)


HDR = "/* GENERATED by model/design.py from model/tms_params.py - do not edit. */\n"


def main():
    report = ["# Controller design report (generated)\n",
              "Generated by `python3 model/design.py`. Every number below is computed from "
              "`model/tms_params.py`; nothing here is measured on hardware.\n"]

    # ---- plant params header
    lines = [HDR, "#ifndef PLANT_PARAMS_GEN_H\n#define PLANT_PARAMS_GEN_H\n\n"]
    for k, v in P.items():
        lines.append(f"#define PP_{k} ({float(v)!r})\n")
    for k, v in S.items():
        lines.append(f"#define PS_{k} ({float(v)!r})\n")
    lines.append("\n#endif\n")
    write("src/plant/plant_params_gen.h", "".join(lines))

    # ---- Simulink workspace
    m = ["% GENERATED by model/design.py from model/tms_params.py - do not edit.\n",
         "% Loaded by build_tms_plant.m into the model workspace.\n"]
    for k, v in {**P, **S}.items():
        m.append(f"p.{k} = {float(v)!r};\n")
    m.append(f"p.TS_PLANT = 0.1;\n")
    write("simulink/tms_params.m", "".join(m))

    # ---- PID / gain-scheduled PID
    report.append("\n## PID and gain-scheduled PID (SIMC from a FOPDT fit)\n\n"
                  "| pump flow (kg/s) | UA cold plate (W/K) | K (K/W) | tau (s) | theta (s) | Kc (W/K) | Ti (s) |\n"
                  "|---|---|---|---|---|---|---|\n")
    gs_kc, gs_ti = [], []
    for md in C["GS_MDOT"]:
        k, tau, theta = fopdt_from_step(md)
        kc, ti, _ = simc_pid(k, tau, theta)
        gs_kc.append(kc)
        gs_ti.append(ti)
        _, _, _, ua = battery_model(md)
        report.append(f"| {md:.2f} | {ua:.0f} | {k:.3e} | {tau:.0f} | {theta:.0f} | {kc:.0f} | {ti:.0f} |\n")
    i_nom = C["GS_MDOT"].index(C["MDOT_LIN"])
    report.append(f"\nIntegrating-process SIMC rule, tau_c = theta. Fixed PID uses the {C['MDOT_LIN']} kg/s row for every condition.\n")

    # ---- LQG
    ts = C["TS"]
    md = C["MDOT_LIN"]
    ad, bd, cy = augmented(md, ts)
    a3, b3 = ad[:3, :3], bd[:3]
    qx = np.diag([C["Q_TB"], 1e-4, 1e-9])
    k_lqr = dlqr(a3, b3, qx, np.array([[C["R_U"]]]))
    qn = np.diag([C["KF_Q_T"], C["KF_Q_T"], C["KF_Q_ACT"], C["KF_Q_D"], C["KF_Q_D"]])
    rn = np.diag([C["KF_R_TB"], C["KF_R_TC"]])
    l_kf = kalman(ad, cy, qn, rn)
    mt = target_matrix(md)
    cl_eig = np.linalg.eigvals(a3 - b3 @ k_lqr)
    obs_eig = np.linalg.eigvals(ad - ad @ l_kf @ cy)  # predictor: A(I-LC)
    report.append("\n## LQG (offset-free, disturbance-augmented)\n\n"
                  f"Linearised at pump flow {md} kg/s, Ts = {ts} s.\n\n"
                  f"- LQR gain K = {np.array2string(k_lqr[0], precision=4)}\n"
                  f"- closed-loop |eig| = {np.array2string(np.abs(cl_eig), precision=5)}\n"
                  f"- estimator |eig| = {np.array2string(np.abs(obs_eig), precision=5)}\n")

    # ---- MPC
    h, f_x, f_r, f_us, f_up, f_xs, lmax, lmin = mpc_matrices(md)
    report.append("\n## MPC (condensed QP, box constraints, FISTA)\n\n"
                  "Terminal cost from the DARE (unconstrained MPC = LQR at Ts = MPC_TS).\n"
                  f"Horizon N = {C['MPC_N']} steps of {C['MPC_TS']} s "
                  f"({C['MPC_N'] * C['MPC_TS']:.0f} s), {C['MPC_ITERS']} fixed iterations.\n"
                  f"Hessian eigenvalues {lmin:.3e} .. {lmax:.3e} (condition {lmax / lmin:.1f}).\n")

    # ---- controller header
    g = [HDR, "#ifndef TMS_GAINS_GEN_H\n#define TMS_GAINS_GEN_H\n\n",
         f"#define TMS_TS_S ({C['TS']}f)\n",
         f"#define TMS_U_MIN ({C['U_MIN']}f)\n#define TMS_U_MAX ({C['U_MAX']}f)\n",
         f"#define TMS_DU_MAX ({C['DU_MAX']}f)\n",
         f"#define TMS_MDOT_B_MIN ({P['MDOT_B_MIN']}f)\n#define TMS_MDOT_B_MAX ({P['MDOT_B_MAX']}f)\n",
         f"#define TMS_MDOT_M_MIN ({P['MDOT_M_MIN']}f)\n#define TMS_MDOT_M_MAX ({P['MDOT_M_MAX']}f)\n",
         f"#define TMS_Q_CHILL_MAX_25 ({P['Q_CHILL_MAX_25']}f)\n",
         f"#define TMS_Q_CHILL_AMB_COEF ({P['Q_CHILL_AMB_COEF']}f)\n",
         f"#define TMS_T_EVAP ({P['T_EVAP']}f)\n#define TMS_EPS_CHILLER ({P['EPS_CHILLER']}f)\n",
         f"#define TMS_CP_COOLANT ({P['CP_COOLANT']}f)\n",
         f"#define TMS_T_COOL_M_TARGET ({C['T_COOL_M_TARGET']}f)\n",
         f"#define TMS_KP_FAN ({C['KP_FAN']}f)\n#define TMS_KI_FAN ({C['KI_FAN']}f)\n\n",
         "/* PID */\n",
         f"#define PID_KC ({fl(gs_kc[i_nom])})\n#define PID_TI ({fl(gs_ti[i_nom])})\n",
         f"#define GS_N ({len(C['GS_MDOT'])})\n",
         c_arr("GS_MDOT", C["GS_MDOT"]), c_arr("GS_KC", gs_kc), c_arr("GS_TI", gs_ti),
         "\n/* LQG: states [T_b, T_cb, Q_act, d_b, d_c], outputs [T_b, T_cb] */\n",
         c_arr("LQG_AD", ad), c_arr("LQG_BD", bd[:, 0]), c_arr("LQG_L", l_kf),
         c_arr("LQG_K", k_lqr[0]), c_arr("TGT_M", mt),
         f"#define TGT_CB ({P['C_BATT']}f)\n#define TGT_CC ({P['C_COOL_B']}f)\n",
         "\n/* MPC */\n",
         f"#define MPC_N ({C['MPC_N']})\n#define MPC_DECIM ({int(round(C['MPC_TS'] / C['TS']))})\n",
         f"#define MPC_ITERS ({C['MPC_ITERS']})\n",
         f"#define MPC_INV_L ({fl(1.0 / lmax)})\n",
         f"#define MPC_MU ({fl(lmin)})\n",
         c_arr("MPC_H", h), c_arr("MPC_FX", f_x), c_arr("MPC_FR", f_r),
         c_arr("MPC_FUS", f_us), c_arr("MPC_FUP", f_up), c_arr("MPC_FXS", f_xs),
         "\n/* Derating tables */\n",
         f"#define DR_N_DIS ({len(D['BATT_DIS_T'])})\n", c_arr("DR_DIS_T", D["BATT_DIS_T"]),
         c_arr("DR_DIS_KW", D["BATT_DIS_KW"]),
         f"#define DR_N_CHG ({len(D['BATT_CHG_T'])})\n", c_arr("DR_CHG_T", D["BATT_CHG_T"]),
         c_arr("DR_CHG_KW", D["BATT_CHG_KW"]),
         f"#define DR_N_MOT ({len(D['MOTOR_T'])})\n", c_arr("DR_MOT_T", D["MOTOR_T"]),
         c_arr("DR_MOT_FRAC", D["MOTOR_FRAC"]),
         f"#define DR_SLEW_KW_PER_S ({D['SLEW_KW_PER_S']}f)\n",
         "\n#endif\n"]
    write("src/ctrl/tms_gains_gen.h", "".join(g))
    write("docs/generated/design-report.md", "".join(report))
    print("".join(report))


if __name__ == "__main__":
    main()
