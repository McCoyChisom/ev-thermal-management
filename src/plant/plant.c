/* plant.c - see plant.h and docs/plant-model.md */
#include "plant.h"

#include <math.h>

#include "plant_params_gen.h"

static double clampd(double x, double lo, double hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

double plant_r_pack(double t_b)
{
    const double f = exp(PP_R_TEMP_COEF * (25.0 - t_b));
    return PP_R25_PACK * fmin(f, PP_R_MAX_FACTOR);
}

static double ua_flow(double wall, double h0, double mdot)
{
    const double m = fmax(mdot, 1e-4);
    const double h = h0 * pow(m / PP_MDOT_REF, 0.8);
    return 1.0 / (1.0 / wall + 1.0 / h);
}

double plant_chiller_cap(double t_cb, double mdot_b, double t_amb)
{
    const double cap_amb = PP_Q_CHILL_MAX_25 * (1.0 - PP_Q_CHILL_AMB_COEF * fmax(t_amb - 25.0, 0.0));
    const double cap_evap = PP_EPS_CHILLER * mdot_b * PP_CP_COOLANT * (t_cb - PP_T_EVAP);
    return fmax(0.0, fmin(cap_amb, cap_evap));
}

static double q_applied(const double *x, double t_amb)
{
    return clampd(x[PX_Q_ACT], -PP_Q_HEAT_MAX, plant_chiller_cap(x[PX_T_CB], x[PX_MDOT_B], t_amb));
}

void plant_init(plant_state_t *s, double t_init, double soc)
{
    s->x[PX_T_B] = t_init;
    s->x[PX_T_CB] = t_init;
    s->x[PX_Q_ACT] = 0.0;
    s->x[PX_MDOT_B] = PP_MDOT_B_MIN;
    s->x[PX_T_M] = t_init;
    s->x[PX_T_CM] = t_init;
    s->x[PX_MDOT_M] = PP_MDOT_M_MIN;
    s->x[PX_SOC] = soc;
}

void plant_deriv(const plant_state_t *s, const plant_input_t *u, double dx[PX_N])
{
    const double *x = s->x;
    const double t_amb = u->t_amb;
    const double i = u->p_batt / PP_V_NOM;
    const double q_gen = i * i * plant_r_pack(x[PX_T_B]);
    const double ua_b = ua_flow(PP_UA_B_WALL, PP_H0_B, x[PX_MDOT_B]);
    const double q_app = q_applied(x, t_amb);
    const double cap = plant_chiller_cap(x[PX_T_CB], x[PX_MDOT_B], t_amb);
    const double q_target = clampd(u->q_cmd, -PP_Q_HEAT_MAX, cap);

    const double ua_m = ua_flow(PP_UA_M_WALL, PP_H0_M, x[PX_MDOT_M]);
    const double ua_rad = PP_UA_RAD_0 + PP_UA_RAD_FAN * u->fan + PP_UA_RAD_SPEED * u->v;
    const double c_dot = fmax(x[PX_MDOT_M], 1e-4) * PP_CP_COOLANT;
    const double q_rad = c_dot * (1.0 - exp(-ua_rad / c_dot)) * (x[PX_T_CM] - t_amb);

    const double mdot_b_target =
        u->pump_b_failed ? 0.0 : clampd(u->mdot_b_cmd, PP_MDOT_B_MIN, PP_MDOT_B_MAX);

    dx[PX_T_B] = (q_gen - ua_b * (x[PX_T_B] - x[PX_T_CB]) - PP_UA_PACK_AMB * (x[PX_T_B] - t_amb)) / PP_C_BATT;
    dx[PX_T_CB] = (ua_b * (x[PX_T_B] - x[PX_T_CB]) - q_app + PP_UA_COOL_B_AMB * (t_amb - x[PX_T_CB])) / PP_C_COOL_B;
    dx[PX_Q_ACT] = (q_target - x[PX_Q_ACT]) / PP_TAU_THERMAL_ACT;
    dx[PX_MDOT_B] = (mdot_b_target - x[PX_MDOT_B]) / PP_TAU_PUMP;
    dx[PX_T_M] = (u->p_loss_m - ua_m * (x[PX_T_M] - x[PX_T_CM])) / PP_C_MOTOR;
    dx[PX_T_CM] = (ua_m * (x[PX_T_M] - x[PX_T_CM]) - q_rad) / PP_C_COOL_M;
    dx[PX_MDOT_M] = (clampd(u->mdot_m_cmd, PP_MDOT_M_MIN, PP_MDOT_M_MAX) - x[PX_MDOT_M]) / PP_TAU_PUMP;
    dx[PX_SOC] = -u->p_batt / (PP_CAP_KWH * 3.6e6);
}

static void rk4(plant_state_t *s, const plant_input_t *u, double h)
{
    double k1[PX_N], k2[PX_N], k3[PX_N], k4[PX_N];
    plant_state_t t;
    plant_deriv(s, u, k1);
    for (int i = 0; i < PX_N; i++) {
        t.x[i] = s->x[i] + 0.5 * h * k1[i];
    }
    plant_deriv(&t, u, k2);
    for (int i = 0; i < PX_N; i++) {
        t.x[i] = s->x[i] + 0.5 * h * k2[i];
    }
    plant_deriv(&t, u, k3);
    for (int i = 0; i < PX_N; i++) {
        t.x[i] = s->x[i] + h * k3[i];
    }
    plant_deriv(&t, u, k4);
    for (int i = 0; i < PX_N; i++) {
        s->x[i] += h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    }
}

void plant_step(plant_state_t *s, const plant_input_t *u, double dt)
{
    const int n = (int)ceil(dt / 0.1 - 1e-9);
    const double h = dt / (double)((n > 0) ? n : 1);
    for (int k = 0; k < ((n > 0) ? n : 1); k++) {
        rk4(s, u, h);
    }
}

void plant_aux(const plant_state_t *s, const plant_input_t *u, plant_aux_t *aux)
{
    const double i = u->p_batt / PP_V_NOM;
    aux->q_gen = i * i * plant_r_pack(s->x[PX_T_B]);
    aux->q_applied = q_applied(s->x, u->t_amb);
    aux->chill_cap = plant_chiller_cap(s->x[PX_T_CB], s->x[PX_MDOT_B], u->t_amb);
    const double cop = fmax(PP_COP_MIN, PP_COP_20 - PP_COP_AMB_COEF * (u->t_amb - 20.0));
    const double q = aux->q_applied;
    const double p_hvac = (q >= 0.0) ? q / cop : -q / PP_ETA_HEATER;
    const double mb = s->x[PX_MDOT_B];
    const double mm = s->x[PX_MDOT_M];
    aux->p_thermal_elec = p_hvac + PP_K_PUMP_POWER * (mb * mb * mb + mm * mm * mm) + 400.0 * u->fan;
}
