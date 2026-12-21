/* plantnode.c - see plantnode.h */
#include "plantnode.h"

#include <math.h>
#include <string.h>

#include "plant_params_gen.h"

#define P_MOTOR_MAX_W 160000.0
#define CMD_TIMEOUT_S 0.5     /* actuators fall back when commands stop */
#define PUMP_FAULT_REPORT_S 2.0 /* pump driver flags a fault after 2 s */

static uint64_t xorshift(uint64_t *s)
{
    uint64_t x = *s;
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    *s = x;
    return x;
}

static double gauss(plantnode_t *pn)
{
    const double u1 = ((double)(xorshift(&pn->rng) >> 11) + 1.0) / 9007199254740993.0;
    const double u2 = (double)(xorshift(&pn->rng) >> 11) / 9007199254740992.0;
    return sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2);
}

void plantnode_init(plantnode_t *pn, const scenario_t *sc, uint64_t seed)
{
    memset(pn, 0, sizeof *pn);
    pn->sc = sc;
    pn->rng = seed ? seed : 0x9E3779B97F4A7C15ull;
    pn->noise = true;
    plant_init(&pn->ps, sc->t_init, sc->soc0);
    pn->m.t_b_max = -1e9;
    pn->m.t_b_min = 1e9;
    pn->m.t_soc80 = -1.0;
    pn->m.first_q = true;
    /* actuator defaults before the ECU speaks: pumps at minimum, no chiller */
    pn->cmd.mdot_b = (float)PP_MDOT_B_MIN;
    pn->cmd.mdot_m = (float)PP_MDOT_M_MIN;
}

bool plantnode_fault_active(const plantnode_t *pn)
{
    return pn->sc->fault != FI_NONE && pn->t >= pn->sc->fault_t_s;
}

void plantnode_on_frame(plantnode_t *pn, const can_frame_t *f)
{
    uint8_t ctr;
    if (f->id == TMS_CAN_ID_TMS_COMMAND) {
        tms_command_t c;
        if (dec_tms_command(f, &c, &ctr) == CAN_OK) {
            pn->cmd = c;
            pn->cmd_age_s = 0.0;
            pn->cmd_seen = true;
        }
    } else if (f->id == TMS_CAN_ID_TMS_LIMITS) {
        tms_limits_t l;
        if (dec_tms_limits(f, &l, &ctr) == CAN_OK) {
            pn->lim = l;
            pn->lim_seen = true;
        }
    }
}

void plantnode_step(plantnode_t *pn, double dt)
{
    const scenario_t *sc = pn->sc;
    demand_t d;
    scenario_demand(sc, pn->t, pn->ps.x[PX_SOC], &d);
    pn->cmd_age_s += dt;

    /* --- actuators: ECU command, or fallback when commands stop --- */
    plant_input_t *u = &pn->pin;
    if (pn->cmd_seen && pn->cmd_age_s <= CMD_TIMEOUT_S) {
        u->q_cmd = pn->cmd.q_cmd;
        u->mdot_b_cmd = pn->cmd.mdot_b;
        u->mdot_m_cmd = pn->cmd.mdot_m;
        u->fan = pn->cmd.fan;
    } else {
        u->q_cmd = 0.0; /* chiller/heater off, pumps and fan full */
        u->mdot_b_cmd = PP_MDOT_B_MAX;
        u->mdot_m_cmd = PP_MDOT_M_MAX;
        u->fan = 1.0;
    }
    u->t_amb = sc->t_amb;
    u->v = d.v;
    u->pump_b_failed = (sc->fault == FI_PUMP_B_FAIL) && plantnode_fault_active(pn);

    /* --- powertrain under the ECU's limits --- */
    const double dis_lim = pn->lim_seen ? (double)pn->lim.p_dis_max_kw * 1000.0 : 0.0;
    const double chg_lim = pn->lim_seen ? (double)pn->lim.p_chg_max_kw * 1000.0 : 0.0;
    const double mot_lim = pn->lim_seen ? (double)pn->lim.motor_frac * P_MOTOR_MAX_W : 0.0;
    const double p_other = PP_P_AUX + pn->aux.p_thermal_elec;
    double p_wheel = d.p_wheel;
    double p_batt;
    bool derated = false;
    if (sc->kind == SC_CHARGE) {
        const double p_chg = fmin(d.p_charge, chg_lim);
        derated = d.p_charge > chg_lim + 1.0;
        p_batt = -p_chg; /* charger also feeds the thermal loads */
        p_wheel = 0.0;
        pn->m.e_charged_j += p_chg * dt;
    } else {
        if (p_wheel > 0.0) {
            double p_w = fmin(p_wheel, mot_lim);
            double pb = p_w / PP_ETA_DRIVE + p_other;
            if (pb > dis_lim) {
                p_w = fmax(0.0, (dis_lim - p_other) * PP_ETA_DRIVE);
                pb = p_w / PP_ETA_DRIVE + p_other;
            }
            derated = p_w < p_wheel - 1.0;
            pn->m.e_deficit_j += (p_wheel - p_w) * dt;
            p_wheel = p_w;
            p_batt = pb;
        } else {
            /* regen limited by the charge limit; friction brakes take the rest */
            double pb = p_wheel * PP_ETA_DRIVE + p_other;
            if (pb < -chg_lim) {
                pb = -chg_lim;
            }
            p_batt = pb;
        }
    }
    pn->p_wheel_req = d.p_wheel;
    pn->p_wheel = p_wheel;
    pn->p_batt = p_batt;
    u->p_batt = p_batt;
    u->p_loss_m = (sc->kind == SC_CHARGE) ? 0.0
                  : (1.0 - PP_ETA_DRIVE) * fabs(p_wheel) + ((d.v > 0.1) ? PP_P_LOSS_IDLE : 0.0);

    plant_step(&pn->ps, u, dt);
    plant_aux(&pn->ps, u, &pn->aux);
    pn->t += dt;

    /* --- metrics (true plant states, not sensor values) --- */
    pn_metrics_t *m = &pn->m;
    /* the setpoint applies to the hottest cell: lumped mean + hot-spot offset */
    const double tb = pn->ps.x[PX_T_B] + PS_T_CELL_HOTSPOT;
    const double sp = scenario_setpoint(sc, pn->t);
    const double e = tb - sp;
    m->t_err_iae += fabs(e) * dt;
    if (pn->t > 600.0) {
        m->t_err_sq_settled += e * e * dt;
        m->settled_time += dt;
    }
    m->t_err_sq += e * e * dt;
    m->t_b_max = fmax(m->t_b_max, tb);
    m->t_b_min = fmin(m->t_b_min, tb);
    if (e > 5.0) {
        m->time_over_5 += dt;
    }
    if (tb > 45.0) {
        m->time_over_45 += dt;
    }
    if (derated) {
        m->time_derated += dt;
    }
    m->e_thermal_j += pn->aux.p_thermal_elec * dt;
    if (!m->first_q) {
        m->du_sum += fabs(u->q_cmd - m->last_q_cmd);
    }
    m->first_q = false;
    m->last_q_cmd = u->q_cmd;
    if (m->t_soc80 < 0.0 && sc->kind == SC_CHARGE && pn->ps.x[PX_SOC] >= 0.8) {
        m->t_soc80 = pn->t;
    }
    m->duration = pn->t;
}

int plantnode_tx(plantnode_t *pn, can_frame_t out[PN_MAX_TX])
{
    const scenario_t *sc = pn->sc;
    const bool fault = plantnode_fault_active(pn);
    const double nz = pn->noise ? 1.0 : 0.0;
    int n = 0;

    /* BMS_Thermal */
    bms_thermal_t b;
    double tcell = pn->ps.x[PX_T_B] + PS_T_CELL_HOTSPOT + nz * PS_NOISE_T_CELL * gauss(pn);
    if (fault && sc->fault == FI_CELL_SENSOR_STUCK) {
        if (!pn->stuck_set) {
            pn->stuck_value = tcell;
            pn->stuck_set = true;
        }
        tcell = pn->stuck_value;
    }
    b.t_cell_max = (float)tcell;
    b.t_cell_min = (float)(pn->ps.x[PX_T_B] - 1.0);
    b.i_pack = (float)(pn->p_batt / PP_V_NOM);
    b.soc = (float)(pn->ps.x[PX_SOC] * 100.0);
    b.bms_sensor_fault = false;
    if (fault && sc->fault == FI_CELL_SENSOR_OOR) {
        b.t_cell_max = 150.0f; /* open-circuit NTC reads as very hot here */
    }
    if (!(fault && sc->fault == FI_BMS_FRAME_LOSS)) {
        enc_bms_thermal(&b, pn->ctr[0]++, &out[n]);
        if (fault && sc->fault == FI_BMS_FRAME_CRC) {
            out[n].data[1] ^= 0x04u; /* bit flip after the CRC was computed */
        }
        n++;
    }

    /* TMS_Sensors */
    tms_sensors_t s;
    s.t_cool_b = (float)(pn->ps.x[PX_T_CB] + nz * PS_NOISE_T_COOL * gauss(pn));
    s.t_cool_m = (float)(pn->ps.x[PX_T_CM] + nz * PS_NOISE_T_COOL * gauss(pn));
    s.t_amb = (float)sc->t_amb;
    s.pump_b_fault = sc->fault == FI_PUMP_B_FAIL && pn->t >= sc->fault_t_s + PUMP_FAULT_REPORT_S;
    s.pump_m_fault = false;
    s.chiller_fault = false;
    enc_tms_sensors(&s, pn->ctr[1]++, &out[n++]);

    /* MCU_Thermal */
    mcu_thermal_t mc;
    mc.t_motor = (float)(pn->ps.x[PX_T_M] + nz * PS_NOISE_T_MOTOR * gauss(pn));
    mc.t_inverter = (float)(pn->ps.x[PX_T_M] - 10.0);
    mc.v_kmh = (float)(pn->pin.v * 3.6);
    enc_mcu_thermal(&mc, pn->ctr[2]++, &out[n++]);

    /* VCU_ThermalReq */
    vcu_req_t r;
    r.setpoint = (float)scenario_setpoint(sc, pn->t);
    r.mode_req = (sc->kind == SC_CHARGE) ? 1u : 0u;
    r.ctrl_sel = 0u;
    enc_vcu_req(&r, pn->ctr[3]++, &out[n++]);
    return n;
}
