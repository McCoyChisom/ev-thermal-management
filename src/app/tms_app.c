/* tms_app.c - see tms_app.h and docs/functional-spec.md */
#include "tms_app.h"

#include <math.h>
#include <string.h>

#include "tms_gains_gen.h"

#define PERIOD_FAST_MS 100u
#define RX_TIMEOUT_MS 300u     /* 3 x 100 ms cycle */
#define RX_TIMEOUT_REQ_MS 3000u
#define STARTUP_GRACE_MS 2000u

static float clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static float table(const float *xs, const float *ys, int n, float x)
{
    return gs_interp(xs, ys, n, x);
}

float derate_batt_dis_kw(float t_cell)
{
    return table(DR_DIS_T, DR_DIS_KW, DR_N_DIS, t_cell);
}

float derate_batt_chg_kw(float t_cell)
{
    return table(DR_CHG_T, DR_CHG_KW, DR_N_CHG, t_cell);
}

float derate_motor_frac(float t_motor)
{
    return table(DR_MOT_T, DR_MOT_FRAC, DR_N_MOT, t_motor);
}

float slew(float prev, float target, float up_per_s, float down_per_s, float dt)
{
    if (target > prev) {
        return fminf(target, prev + up_per_s * dt);
    }
    return fmaxf(target, prev - down_per_s * dt);
}

/* Same capacity law as the plant, evaluated on measured values: the
 * chiller cannot remove more than its rated power at this ambient, nor more
 * than the coolant can give up before reaching the evaporator temperature. */
float chiller_capacity_est(float t_cb, float mdot_b, float t_amb)
{
    const float cap_amb = TMS_Q_CHILL_MAX_25 * (1.0f - TMS_Q_CHILL_AMB_COEF * fmaxf(t_amb - 25.0f, 0.0f));
    const float cap_evap = TMS_EPS_CHILLER * mdot_b * TMS_CP_COOLANT * (t_cb - TMS_T_EVAP);
    return fmaxf(0.0f, fminf(cap_amb, cap_evap));
}

void tms_app_init(tms_app_t *a, ctrl_id_t ctrl)
{
    memset(a, 0, sizeof *a);
    a->mode = TMS_MODE_INIT;
    a->ctrl_id = ctrl;
    a->setpoint = TMS_DEFAULT_SP_DRIVE;
    a->mdot_b = TMS_MDOT_B_MIN;
    a->mdot_m = TMS_MDOT_M_MIN;
    a->motor_frac = 0.0f;
    rxm_init(&a->rx.rx_bms, RX_TIMEOUT_MS);
    rxm_init(&a->rx.rx_sens, RX_TIMEOUT_MS);
    rxm_init(&a->rx.rx_mcu, RX_TIMEOUT_MS);
    rxm_init(&a->rx.rx_req, RX_TIMEOUT_REQ_MS);
}

void tms_app_on_frame(tms_app_t *a, const can_frame_t *f, uint32_t now_ms)
{
    uint8_t ctr = 0u;
    can_status_t st;
    switch (f->id) {
    case TMS_CAN_ID_BMS_THERMAL: {
        bms_thermal_t v;
        st = dec_bms_thermal(f, &v, &ctr);
        if (rxm_on_frame(&a->rx.rx_bms, st, ctr, now_ms)) {
            a->rx.bms = v;
        }
        break;
    }
    case TMS_CAN_ID_TMS_SENSORS: {
        tms_sensors_t v;
        st = dec_tms_sensors(f, &v, &ctr);
        if (rxm_on_frame(&a->rx.rx_sens, st, ctr, now_ms)) {
            a->rx.sens = v;
        }
        break;
    }
    case TMS_CAN_ID_MCU_THERMAL: {
        mcu_thermal_t v;
        st = dec_mcu_thermal(f, &v, &ctr);
        if (rxm_on_frame(&a->rx.rx_mcu, st, ctr, now_ms)) {
            a->rx.mcu = v;
        }
        break;
    }
    case TMS_CAN_ID_VCU_REQ: {
        vcu_req_t v;
        st = dec_vcu_req(f, &v, &ctr);
        if (rxm_on_frame(&a->rx.rx_req, st, ctr, now_ms)) {
            a->rx.req = v;
        }
        break;
    }
    default:
        break; /* not ours */
    }
}

static rxm_state_t rx_state(rx_monitor_t *m, uint32_t now_ms)
{
    rxm_state_t s = rxm_state(m, now_ms);
    if (s == RXM_NEVER && now_ms > STARTUP_GRACE_MS) {
        s = RXM_TIMEOUT;
    }
    return s;
}

static uint16_t comm_fault(rxm_state_t s, uint16_t timeout_bit, uint16_t e2e_bit)
{
    if (s == RXM_TIMEOUT) {
        return timeout_bit;
    }
    if (s == RXM_E2E_ERROR) {
        return e2e_bit;
    }
    return 0u;
}

static bool cell_t_available(const tms_app_t *a)
{
    return (a->faults & F_MASK_NO_CELL_T) == 0u && a->rx.rx_bms.n_ok > 0u;
}

static void monitor(tms_app_t *a, uint32_t now_ms)
{
    uint16_t f = 0u;
    const rxm_state_t s_bms = rx_state(&a->rx.rx_bms, now_ms);
    const rxm_state_t s_sens = rx_state(&a->rx.rx_sens, now_ms);
    const rxm_state_t s_mcu = rx_state(&a->rx.rx_mcu, now_ms);
    const rxm_state_t s_req = rx_state(&a->rx.rx_req, now_ms);

    f |= comm_fault(s_bms, F_BMS_TIMEOUT, F_BMS_E2E);
    f |= comm_fault(s_sens, F_SENS_COMM, F_SENS_COMM);
    f |= comm_fault(s_mcu, F_MCU_COMM, F_MCU_COMM);
    f |= comm_fault(s_req, F_VCU_COMM, F_VCU_COMM);

    if (s_bms == RXM_VALID) {
        const float t = a->rx.bms.t_cell_max;
        if (a->rx.bms.bms_sensor_fault || t < TMS_T_CELL_MIN_VALID || t > TMS_T_CELL_MAX_VALID) {
            f |= F_CELL_T_RANGE;
        } else {
            if (a->t_cell_prev_ok && fabsf(t - a->t_cell_prev) > TMS_T_CELL_MAX_RATE) {
                f |= F_CELL_T_RATE;
            }
            if (t != a->stuck_val) {
                a->stuck_val = t;
                a->stuck_since_ms = now_ms;
            } else if ((uint32_t)(now_ms - a->stuck_since_ms) >= TMS_STUCK_TIME_MS) {
                f |= F_CELL_T_STUCK;
            }
            if (t > TMS_T_BATT_SAFE) {
                f |= F_BATT_OVERTEMP;
            }
            a->t_cell_prev = t;
            a->t_cell_prev_ok = true;
            if ((f & (F_CELL_T_RATE | F_CELL_T_STUCK)) == 0u) {
                a->t_cell_last_valid = t;
            }
        }
    }
    if (s_sens == RXM_VALID) {
        const float tc = a->rx.sens.t_cool_b;
        if (tc < -40.0f || tc > 110.0f || a->rx.sens.t_cool_m < -40.0f || a->rx.sens.t_cool_m > 130.0f) {
            f |= F_COOL_T_RANGE;
        }
        if (a->rx.sens.pump_b_fault) {
            f |= F_PUMP_B;
        }
        if (a->rx.sens.pump_m_fault) {
            f |= F_PUMP_M;
        }
        if (a->rx.sens.chiller_fault) {
            f |= F_CHILLER;
        }
        if (s_bms == RXM_VALID && fabsf(a->rx.bms.t_cell_max - tc) > TMS_PLAUS_DT) {
            if (!a->plaus_active) {
                a->plaus_active = true;
                a->plaus_since_ms = now_ms;
            } else if ((uint32_t)(now_ms - a->plaus_since_ms) >= TMS_PLAUS_TIME_MS) {
                f |= F_CELL_PLAUS;
            }
        } else {
            a->plaus_active = false;
        }
    }
    if (s_mcu == RXM_VALID) {
        const float tm = a->rx.mcu.t_motor;
        if (tm < -40.0f || tm > 220.0f) {
            f |= F_MOTOR_T_RANGE;
        } else if (tm > TMS_T_MOTOR_OVER) {
            f |= F_MOTOR_OVERTEMP;
        }
    }

    a->faults_now = f;
    for (unsigned b = 0; b < 16u; b++) {
        if ((f & (1u << b)) != 0u) {
            if (a->debounce[b] < 255u) {
                a->debounce[b]++;
            }
            if (a->debounce[b] >= TMS_DEBOUNCE_N) {
                a->faults |= (uint16_t)(1u << b);
            }
        } else {
            a->debounce[b] = 0u;
        }
    }
}

static void mode_manager(tms_app_t *a)
{
    if (a->mode == TMS_MODE_SAFE) {
        return; /* latched until the next ignition cycle */
    }
    if ((a->faults & F_MASK_SAFE) != 0u) {
        a->mode = TMS_MODE_SAFE;
        return;
    }
    if ((a->faults & F_MASK_DEGRADED) != 0u) {
        a->mode = TMS_MODE_DEGRADED;
        return;
    }
    if (a->mode == TMS_MODE_INIT && a->rx.rx_bms.n_ok > 0u && a->rx.rx_sens.n_ok > 0u) {
        a->mode = TMS_MODE_NORMAL;
        const float t = a->rx.bms.t_cell_max;
        ctrl_init(&a->ctrl, a->ctrl_id, t, a->rx.sens.t_cool_b, 0.0f);
        a->lim_dis_kw = derate_batt_dis_kw(t);
        a->lim_chg_kw = derate_batt_chg_kw(t);
        a->motor_frac = (a->rx.rx_mcu.n_ok > 0u) ? derate_motor_frac(a->rx.mcu.t_motor) : 0.5f;
        a->started = true;
    }
}

static void derate(tms_app_t *a)
{
    const float dt = (float)PERIOD_FAST_MS / 1000.0f;
    float dis = 0.0f;
    float chg = 0.0f;
    float mot = 0.0f;
    if (a->mode == TMS_MODE_NORMAL || a->mode == TMS_MODE_DEGRADED) {
        if (cell_t_available(a)) {
            dis = derate_batt_dis_kw(a->rx.bms.t_cell_max);
            chg = derate_batt_chg_kw(a->rx.bms.t_cell_max);
        } else {
            dis = TMS_LIMP_DIS_KW;
            chg = TMS_LIMP_CHG_KW;
        }
        if (a->mode == TMS_MODE_DEGRADED) {
            dis = fminf(dis, TMS_LIMP_DIS_KW);
            chg = fminf(chg, TMS_LIMP_CHG_KW);
        }
        mot = ((a->faults & (F_MCU_COMM | F_MOTOR_T_RANGE)) == 0u && a->rx.rx_mcu.n_ok > 0u)
                  ? derate_motor_frac(a->rx.mcu.t_motor)
                  : 0.5f;
    }
    if (a->mode == TMS_MODE_SAFE) {
        a->lim_dis_kw = 0.0f; /* immediate */
        a->lim_chg_kw = 0.0f;
        a->motor_frac = 0.0f;
        a->hv_off_request = true;
        return;
    }
    if (a->mode == TMS_MODE_INIT) {
        a->lim_dis_kw = 0.0f;
        a->lim_chg_kw = 0.0f;
        a->motor_frac = 0.0f;
        return;
    }
    a->lim_dis_kw = slew(a->lim_dis_kw, dis, TMS_DERATE_UP_KW_S, TMS_DERATE_DOWN_KW_S, dt);
    a->lim_chg_kw = slew(a->lim_chg_kw, chg, TMS_DERATE_UP_KW_S, TMS_DERATE_DOWN_KW_S, dt);
    a->motor_frac = slew(a->motor_frac, mot, 0.1f, 1.0f, dt);
}

void tms_app_step_100ms(tms_app_t *a, uint32_t now_ms)
{
    a->now_ms = now_ms;
    monitor(a, now_ms);
    mode_manager(a);
    derate(a);
}

static void motor_loop(tms_app_t *a)
{
    const bool sens_ok = (a->faults & (F_SENS_COMM | F_COOL_T_RANGE)) == 0u && a->rx.rx_sens.n_ok > 0u;
    const bool mcu_ok = (a->faults & (F_MCU_COMM | F_MOTOR_T_RANGE)) == 0u && a->rx.rx_mcu.n_ok > 0u;
    if (!sens_ok || !mcu_ok || a->mode == TMS_MODE_SAFE) {
        a->fan = 1.0f;
        a->mdot_m = TMS_MDOT_M_MAX;
        return;
    }
    const float e = a->rx.sens.t_cool_m - TMS_T_COOL_M_TARGET;
    const float p = TMS_KP_FAN * e;
    const float fan_unsat = p + a->fan_i + TMS_KI_FAN * TMS_TS_S * e;
    /* conditional integration: freeze the integrator while saturated */
    if (!((fan_unsat > 1.0f && e > 0.0f) || (fan_unsat < 0.0f && e < 0.0f))) {
        a->fan_i += TMS_KI_FAN * TMS_TS_S * e;
    }
    a->fan = clampf(p + a->fan_i, 0.0f, 1.0f);
    const float k = clampf((a->rx.mcu.t_motor - 60.0f) / 40.0f, 0.0f, 1.0f);
    a->mdot_m = TMS_MDOT_M_MIN + (TMS_MDOT_M_MAX - TMS_MDOT_M_MIN) * k;
}

void tms_app_step_1s(tms_app_t *a, uint32_t now_ms)
{
    a->now_ms = now_ms;
    if (a->mode == TMS_MODE_INIT || a->mode == TMS_MODE_OFF) {
        a->u = 0.0f;
        a->fan = 0.0f;
        return;
    }
    /* setpoint: from the VCU when valid, else the default for the mode */
    if ((a->faults & F_VCU_COMM) == 0u && a->rx.rx_req.n_ok > 0u) {
        a->setpoint = clampf(a->rx.req.setpoint, 5.0f, 40.0f);
    } else {
        a->setpoint = (a->rx.req.mode_req == 1u) ? TMS_DEFAULT_SP_CHARGE : TMS_DEFAULT_SP_DRIVE;
    }

    const bool sens_ok = (a->faults & (F_SENS_COMM | F_COOL_T_RANGE)) == 0u;
    const float cap = sens_ok ? chiller_capacity_est(a->rx.sens.t_cool_b, a->mdot_b, a->rx.sens.t_amb)
                              : TMS_U_MAX;
    float u_hi = fminf(TMS_U_MAX, cap);
    if ((a->faults & F_CHILLER) != 0u) {
        u_hi = 0.0f;
    }
    const float u_lo = TMS_U_MIN;

    float u;
    if (a->mode == TMS_MODE_SAFE) {
        u = u_hi;
    } else if (cell_t_available(a) && sens_ok) {
        ctrl_in_t in = {
            .t_b = a->rx.bms.t_cell_max,
            .t_cb = a->rx.sens.t_cool_b,
            .r = a->setpoint,
            .mdot_b = a->mdot_b,
            .u_lo = u_lo,
            .u_hi = u_hi,
        };
        const float uc = ctrl_step(&a->ctrl, &in);
        u = clampf(uc, a->u - TMS_DU_MAX, a->u + TMS_DU_MAX);
        u = clampf(u, u_lo, u_hi);
        ctrl_track(&a->ctrl, &in, u);
    } else if (sens_ok) {
        /* No trustworthy cell temperature, but the coolant sensor works:
         * hold the battery-loop coolant TMS_FALLBACK_DT below the setpoint
         * with a proportional law. Cooling only: heating a pack whose
         * temperature is unknown is not allowed. */
        const float e = a->rx.sens.t_cool_b - (a->setpoint - TMS_FALLBACK_DT);
        u = clampf(TMS_FALLBACK_KP * e, 0.0f, fminf(TMS_DEGRADED_COOL_W, u_hi));
        u = clampf(u, a->u - TMS_DU_MAX, a->u + TMS_DU_MAX);
    } else {
        /* no temperature feedback at all: fixed cooling if the pack was last
         * seen warm, otherwise off */
        u = (a->t_cell_last_valid > a->setpoint - 2.0f) ? fminf(TMS_DEGRADED_COOL_W, u_hi) : 0.0f;
        u = clampf(u, a->u - TMS_DU_MAX, a->u + TMS_DU_MAX);
    }
    a->u = u;

    if (a->mode == TMS_MODE_NORMAL) {
        /* Pump flow follows the heat to be moved: the thermal command, the
         * temperature error and the pack current (Joule heat ~ I^2). It does
         * not depend on the controller type, so all four see the same pump. */
        const float k_u = fabsf(u) / 4000.0f;
        const float k_e = (a->rx.bms.t_cell_max - a->setpoint + 1.0f) / 4.0f;
        const float k_i = fabsf(a->rx.bms.i_pack) / 300.0f;
        const float k = clampf(fmaxf(k_u, fmaxf(k_e, k_i)), 0.0f, 1.0f);
        a->mdot_b = TMS_MDOT_B_MIN + (TMS_MDOT_B_MAX - TMS_MDOT_B_MIN) * k;
    } else {
        a->mdot_b = TMS_MDOT_B_MAX;
    }
    motor_loop(a);
}

void tms_app_outputs(const tms_app_t *a, tms_command_t *cmd, tms_limits_t *lim, tms_status_t *st)
{
    if (cmd != NULL) {
        cmd->q_cmd = a->u;
        cmd->mdot_b = a->mdot_b;
        cmd->mdot_m = a->mdot_m;
        cmd->fan = a->fan;
        cmd->mode = (uint8_t)a->mode;
    }
    if (lim != NULL) {
        lim->p_dis_max_kw = a->lim_dis_kw;
        lim->p_chg_max_kw = a->lim_chg_kw;
        lim->motor_frac = a->motor_frac;
        lim->mode = (uint8_t)a->mode;
        lim->hv_off_request = a->hv_off_request;
    }
    if (st != NULL) {
        st->t_target = a->setpoint;
        st->ctrl_id = (uint8_t)a->ctrl_id;
        st->faults = a->faults;
        st->exec_us = (uint16_t)((a->exec_us > 65535u) ? 65535u : a->exec_us);
    }
}
