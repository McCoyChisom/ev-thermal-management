"""Python reference of the coolant-loop plant.

This is the same set of equations as src/plant/plant.c and as the Simulink
model that simulink/build_tms_plant.m builds. tests/check_plant_equivalence.py
runs this model and the C plant on the same input profile and fails if they
differ by more than 0.01 K.

State vector (index: name, unit):
  0 T_b     battery (lumped cells), degC
  1 T_cb    battery-loop coolant, degC
  2 Q_act   actual chiller(+)/heater(-) power on the coolant, W
  3 mdot_b  battery pump mass flow, kg/s
  4 T_m     e-motor + inverter, degC
  5 T_cm    motor-loop coolant, degC
  6 mdot_m  motor pump mass flow, kg/s
  7 soc     state of charge, 0..1
"""
import math

from tms_params import PLANT as P

N_STATES = 8


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def r_pack(t_b):
    f = math.exp(P["R_TEMP_COEF"] * (25.0 - t_b))
    return P["R25_PACK"] * min(f, P["R_MAX_FACTOR"])


def ua_flow(wall, h0, mdot):
    mdot = max(mdot, 1e-4)
    h = h0 * (mdot / P["MDOT_REF"]) ** 0.8
    return 1.0 / (1.0 / wall + 1.0 / h)


def chiller_cap(t_cb, mdot_b, t_amb):
    cap_amb = P["Q_CHILL_MAX_25"] * (1.0 - P["Q_CHILL_AMB_COEF"] * max(t_amb - 25.0, 0.0))
    cap_evap = P["EPS_CHILLER"] * mdot_b * P["CP_COOLANT"] * (t_cb - P["T_EVAP"])
    return max(0.0, min(cap_amb, cap_evap))


def q_applied(x, t_amb):
    return clamp(x[2], -P["Q_HEAT_MAX"], chiller_cap(x[1], x[3], t_amb))


def deriv(x, u):
    """u: dict with q_cmd, mdot_b_cmd, mdot_m_cmd, fan, p_batt, p_loss_m, v, t_amb."""
    t_b, t_cb, q_act, mdot_b, t_m, t_cm, mdot_m, _soc = x
    t_amb = u["t_amb"]
    i = u["p_batt"] / P["V_NOM"]
    q_gen = i * i * r_pack(t_b)
    ua_b = ua_flow(P["UA_B_WALL"], P["H0_B"], mdot_b)
    q_app = q_applied(x, t_amb)
    cap = chiller_cap(t_cb, mdot_b, t_amb)
    q_target = clamp(u["q_cmd"], -P["Q_HEAT_MAX"], cap)

    ua_m = ua_flow(P["UA_M_WALL"], P["H0_M"], mdot_m)
    ua_rad = P["UA_RAD_0"] + P["UA_RAD_FAN"] * u["fan"] + P["UA_RAD_SPEED"] * u["v"]
    c_dot = max(mdot_m, 1e-4) * P["CP_COOLANT"]
    q_rad = c_dot * (1.0 - math.exp(-ua_rad / c_dot)) * (t_cm - t_amb)

    dx = [0.0] * N_STATES
    dx[0] = (q_gen - ua_b * (t_b - t_cb) - P["UA_PACK_AMB"] * (t_b - t_amb)) / P["C_BATT"]
    dx[1] = (ua_b * (t_b - t_cb) - q_app + P["UA_COOL_B_AMB"] * (t_amb - t_cb)) / P["C_COOL_B"]
    dx[2] = (q_target - q_act) / P["TAU_THERMAL_ACT"]
    dx[3] = (clamp(u["mdot_b_cmd"], P["MDOT_B_MIN"], P["MDOT_B_MAX"]) - mdot_b) / P["TAU_PUMP"]
    dx[4] = (u["p_loss_m"] - ua_m * (t_m - t_cm)) / P["C_MOTOR"]
    dx[5] = (ua_m * (t_m - t_cm) - q_rad) / P["C_COOL_M"]
    dx[6] = (clamp(u["mdot_m_cmd"], P["MDOT_M_MIN"], P["MDOT_M_MAX"]) - mdot_m) / P["TAU_PUMP"]
    dx[7] = -u["p_batt"] / (P["CAP_KWH"] * 3.6e6)
    return dx


def rk4_step(x, u, dt):
    k1 = deriv(x, u)
    k2 = deriv([xi + 0.5 * dt * ki for xi, ki in zip(x, k1)], u)
    k3 = deriv([xi + 0.5 * dt * ki for xi, ki in zip(x, k2)], u)
    k4 = deriv([xi + dt * ki for xi, ki in zip(x, k3)], u)
    return [xi + dt / 6.0 * (a + 2 * b + 2 * c + d)
            for xi, a, b, c, d in zip(x, k1, k2, k3, k4)]


def initial_state(t_init, soc=0.8):
    return [t_init, t_init, 0.0, P["MDOT_B_MIN"], t_init, t_init, P["MDOT_M_MIN"], soc]
