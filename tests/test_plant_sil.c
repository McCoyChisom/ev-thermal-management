/* test_plant_sil.c - plant physics checks and closed-loop SIL regressions. */
#include <string.h>

#include "plant.h"
#include "plant_params_gen.h"
#include "plantnode.h"
#include "tms_app.h"
#include "test.h"

void test_plant_steady_state_balance(void);
void test_plant_steady_state_balance(void)
{
    /* No load, ambient 25 degC, no chiller: everything settles at ambient. */
    plant_state_t s;
    plant_init(&s, 40.0, 0.5);
    plant_input_t u;
    memset(&u, 0, sizeof u);
    u.mdot_b_cmd = 0.2;
    u.mdot_m_cmd = 0.2;
    u.t_amb = 25.0;
    for (int k = 0; k < 400; k++) {
        plant_step(&s, &u, 600.0); /* 400 x 10 min */
    }
    CHECK_NEAR(s.x[PX_T_B], 25.0, 0.05);
    CHECK_NEAR(s.x[PX_T_M], 25.0, 0.05);
    /* Constant Joule heat with a fixed cooling power: at steady state the
     * chiller removes Q_gen + leakage. */
    plant_init(&s, 30.0, 0.5);
    u.p_batt = 100000.0; /* 250 A */
    u.q_cmd = 3000.0;
    for (int k = 0; k < 600; k++) {
        plant_step(&s, &u, 300.0);
    }
    plant_aux_t aux;
    plant_aux(&s, &u, &aux);
    const double leak = PP_UA_PACK_AMB * (s.x[PX_T_B] - 25.0) + PP_UA_COOL_B_AMB * (s.x[PX_T_CB] - 25.0);
    CHECK_NEAR(aux.q_applied, aux.q_gen - leak, 1.0);
    CHECK(s.x[PX_SOC] < 0.5); /* discharging drained the pack */
}

void test_plant_chiller_limits(void);
void test_plant_chiller_limits(void)
{
    CHECK_NEAR(plant_chiller_cap(30.0, 0.3, 25.0), 7000.0, 1e-6);
    CHECK_NEAR(plant_chiller_cap(30.0, 0.3, 45.0), 5600.0, 1e-6);
    CHECK_NEAR(plant_chiller_cap(2.0, 0.3, 25.0), 0.0, 1e-9);
    /* chiller cannot pull coolant below the evaporator temperature */
    plant_state_t s;
    plant_init(&s, 20.0, 0.5);
    plant_input_t u;
    memset(&u, 0, sizeof u);
    u.q_cmd = 7000.0;
    u.mdot_b_cmd = 0.3;
    u.t_amb = 20.0;
    for (int k = 0; k < 2000; k++) {
        plant_step(&s, &u, 1.0);
        CHECK(s.x[PX_T_CB] > PP_T_EVAP - 1e-6);
    }
    /* failed pump: flow decays to zero, no heat leaves through the chiller */
    u.pump_b_failed = true;
    for (int k = 0; k < 30; k++) {
        plant_step(&s, &u, 1.0);
    }
    CHECK(s.x[PX_MDOT_B] < 1e-4);
}

void test_plant_r_pack(void);
void test_plant_r_pack(void)
{
    CHECK_NEAR(plant_r_pack(25.0), PP_R25_PACK, 1e-12);
    CHECK(plant_r_pack(0.0) > plant_r_pack(25.0));
    CHECK_NEAR(plant_r_pack(-60.0), PP_R25_PACK * PP_R_MAX_FACTOR, 1e-12);
}

typedef struct {
    double rms_after600;
    double t_max;
    int final_mode;
    uint16_t faults;
    bool finite;
    bool hv_off;
} sil_result_t;

static sil_result_t sil(const char *scenario, ctrl_id_t c)
{
    static plantnode_t pn;
    static tms_app_t app;
    const scenario_t *sc = scenario_find(scenario);
    sil_result_t r;
    memset(&r, 0, sizeof r);
    if (sc == NULL) {
        return r;
    }
    plantnode_init(&pn, sc, 12345u);
    tms_app_init(&app, c);
    r.finite = true;
    const long steps = (long)(sc->duration_s * 10.0);
    for (long k = 0; k < steps; k++) {
        const uint32_t now = (uint32_t)(k * 100);
        can_frame_t fr[PN_MAX_TX];
        const int n = plantnode_tx(&pn, fr);
        for (int i = 0; i < n; i++) {
            tms_app_on_frame(&app, &fr[i], now);
        }
        tms_app_step_100ms(&app, now);
        if (k % 10 == 0) {
            tms_app_step_1s(&app, now);
        }
        tms_command_t cmd;
        tms_limits_t lim;
        tms_app_outputs(&app, &cmd, &lim, NULL);
        can_frame_t f;
        enc_tms_command(&cmd, (uint8_t)k, &f);
        plantnode_on_frame(&pn, &f);
        enc_tms_limits(&lim, (uint8_t)k, &f);
        plantnode_on_frame(&pn, &f);
        plantnode_step(&pn, 0.1);
        for (int i = 0; i < PX_N; i++) {
            if (!(pn.ps.x[i] == pn.ps.x[i])) {
                r.finite = false;
            }
        }
    }
    r.rms_after600 = (pn.m.settled_time > 0.0) ? sqrt(pn.m.t_err_sq_settled / pn.m.settled_time) : 0.0;
    r.t_max = pn.m.t_b_max;
    r.final_mode = (int)app.mode;
    r.faults = app.faults;
    r.hv_off = app.hv_off_request;
    return r;
}

void test_sil_regulation_all_controllers(void);
void test_sil_regulation_all_controllers(void)
{
    /* Regression bounds, set about 2x above the values measured when the
     * controllers were tuned (docs/sil-results.md). */
    const ctrl_id_t ids[] = {CTRL_PID, CTRL_GSPID, CTRL_LQG, CTRL_MPC};
    for (int i = 0; i < 4; i++) {
        const sil_result_t t = sil("track_hot", ids[i]);
        CHECK(t.finite);
        CHECK(t.rms_after600 < 0.6);
        CHECK(t.t_max < 34.5);
        CHECK(t.final_mode == TMS_MODE_NORMAL && t.faults == 0u);
        const sil_result_t u = sil("urban_hot", ids[i]);
        CHECK(u.finite);
        CHECK(u.rms_after600 < 1.0);
        CHECK(u.final_mode == TMS_MODE_NORMAL && u.faults == 0u);
    }
}

void test_sil_fault_reactions(void);
void test_sil_fault_reactions(void)
{
    sil_result_t r = sil("fault_pump", CTRL_LQG);
    CHECK(r.finite);
    CHECK((r.faults & F_PUMP_B) != 0u);
    CHECK(r.final_mode == TMS_MODE_DEGRADED || r.final_mode == TMS_MODE_SAFE);
    r = sil("fault_sensor_stuck", CTRL_MPC);
    CHECK((r.faults & F_CELL_T_STUCK) != 0u);
    CHECK(r.final_mode == TMS_MODE_DEGRADED);
    r = sil("fault_sensor_oor", CTRL_PID);
    CHECK((r.faults & F_CELL_T_RANGE) != 0u);
    CHECK(r.final_mode == TMS_MODE_DEGRADED);
    r = sil("fault_can_loss", CTRL_GSPID);
    CHECK((r.faults & F_BMS_TIMEOUT) != 0u);
    CHECK(r.final_mode == TMS_MODE_DEGRADED);
    r = sil("fault_can_crc", CTRL_MPC);
    CHECK((r.faults & F_BMS_E2E) != 0u);
    CHECK(r.final_mode == TMS_MODE_DEGRADED);
}
