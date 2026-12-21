/* test_app.c - mode manager, fault monitor, derating behaviour of tms_app,
 * driven with hand-made CAN frames (no plant). */
#include <string.h>

#include "tms_app.h"
#include "test.h"

typedef struct {
    tms_app_t app;
    uint8_t ctr[4];
    uint32_t now;
    float t_cell, t_cool, t_motor, t_amb, i_pack;
    bool send_bms, send_sens, send_mcu, send_req;
    bool bms_bad_crc, pump_fault, chiller_fault;
    float setpoint;
} rig_t;

static void rig_init(rig_t *r, ctrl_id_t c)
{
    memset(r, 0, sizeof *r);
    tms_app_init(&r->app, c);
    r->t_cell = 32.0f;
    r->t_cool = 28.0f;
    r->t_motor = 70.0f;
    r->t_amb = 30.0f;
    r->i_pack = 100.0f;
    r->send_bms = r->send_sens = r->send_mcu = r->send_req = true;
    r->setpoint = 30.0f;
}

/* Advance 100 ms: send frames, run the 100 ms step, every 10th the 1 s step. */
static void rig_tick(rig_t *r)
{
    can_frame_t f;
    if (r->send_bms) {
        bms_thermal_t b = {.t_cell_max = r->t_cell, .t_cell_min = r->t_cell - 2.0f, .i_pack = r->i_pack, .soc = 50.0f};
        enc_bms_thermal(&b, r->ctr[0]++, &f);
        if (r->bms_bad_crc) {
            f.data[7] ^= 0xFFu;
        }
        tms_app_on_frame(&r->app, &f, r->now);
    }
    if (r->send_sens) {
        tms_sensors_t s = {.t_cool_b = r->t_cool, .t_cool_m = 50.0f, .t_amb = r->t_amb,
                           .pump_b_fault = r->pump_fault, .chiller_fault = r->chiller_fault};
        enc_tms_sensors(&s, r->ctr[1]++, &f);
        tms_app_on_frame(&r->app, &f, r->now);
    }
    if (r->send_mcu) {
        mcu_thermal_t m = {.t_motor = r->t_motor, .t_inverter = 60.0f, .v_kmh = 50.0f};
        enc_mcu_thermal(&m, r->ctr[2]++, &f);
        tms_app_on_frame(&r->app, &f, r->now);
    }
    if (r->send_req) {
        vcu_req_t q = {.setpoint = r->setpoint, .mode_req = 0u};
        enc_vcu_req(&q, r->ctr[3]++, &f);
        tms_app_on_frame(&r->app, &f, r->now);
    }
    tms_app_step_100ms(&r->app, r->now);
    if ((r->now % 1000u) == 0u) {
        tms_app_step_1s(&r->app, r->now);
    }
    r->now += 100u;
}

static void rig_run(rig_t *r, uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += 100u) {
        /* tiny jitter so the stuck-sensor check sees a live signal */
        r->t_cell += ((r->now / 100u) % 2u == 0u) ? 0.1f : -0.1f;
        rig_tick(r);
    }
}

void test_app_init_to_normal(void);
void test_app_init_to_normal(void)
{
    rig_t r;
    rig_init(&r, CTRL_LQG);
    CHECK(r.app.mode == TMS_MODE_INIT);
    rig_run(&r, 200u);
    CHECK(r.app.mode == TMS_MODE_NORMAL);
    rig_run(&r, 5000u);
    CHECK(r.app.faults == 0u);
    CHECK_NEAR(r.app.lim_dis_kw, 160.0, 1e-3);
    CHECK(r.app.u > 0.0f); /* 32 degC > 30 setpoint -> cooling */
    CHECK_NEAR(r.app.setpoint, 30.0, 1e-4);
}

void test_app_no_power_before_data(void);
void test_app_no_power_before_data(void)
{
    rig_t r;
    rig_init(&r, CTRL_PID);
    r.send_bms = false;
    rig_run(&r, 1500u);
    CHECK(r.app.mode == TMS_MODE_INIT);
    CHECK_NEAR(r.app.lim_dis_kw, 0.0, 1e-6);
    CHECK_NEAR(r.app.lim_chg_kw, 0.0, 1e-6);
    rig_run(&r, 1000u); /* past the 2 s start-up grace: timeout fault */
    CHECK((r.app.faults & F_BMS_TIMEOUT) != 0u);
    CHECK(r.app.mode == TMS_MODE_DEGRADED);
}

void test_app_bms_timeout_goes_degraded_with_limp_limits(void);
void test_app_bms_timeout_goes_degraded_with_limp_limits(void)
{
    rig_t r;
    rig_init(&r, CTRL_MPC);
    rig_run(&r, 5000u);
    CHECK(r.app.mode == TMS_MODE_NORMAL);
    r.send_bms = false;
    rig_run(&r, 300u);
    CHECK(r.app.mode == TMS_MODE_NORMAL); /* 300 ms timeout not yet exceeded */
    rig_run(&r, 600u);
    CHECK((r.app.faults & F_BMS_TIMEOUT) != 0u);
    CHECK(r.app.mode == TMS_MODE_DEGRADED);
    rig_run(&r, 3000u);
    CHECK_NEAR(r.app.lim_dis_kw, TMS_LIMP_DIS_KW, 1e-3);
    CHECK_NEAR(r.app.lim_chg_kw, TMS_LIMP_CHG_KW, 1e-3);
    CHECK_NEAR(r.app.mdot_b, 0.30, 1e-4);
    CHECK(r.app.u > 0.0f); /* pack last seen warm -> fixed cooling */
    /* latched: frames coming back do not restore NORMAL in this drive cycle */
    r.send_bms = true;
    rig_run(&r, 3000u);
    CHECK(r.app.mode == TMS_MODE_DEGRADED);
}

void test_app_crc_errors_latch_e2e(void);
void test_app_crc_errors_latch_e2e(void)
{
    rig_t r;
    rig_init(&r, CTRL_GSPID);
    rig_run(&r, 3000u);
    r.bms_bad_crc = true;
    rig_run(&r, 700u);
    CHECK((r.app.faults & F_BMS_E2E) != 0u);
    CHECK(r.app.mode == TMS_MODE_DEGRADED);
}

void test_app_overtemp_goes_safe(void);
void test_app_overtemp_goes_safe(void)
{
    rig_t r;
    rig_init(&r, CTRL_LQG);
    rig_run(&r, 3000u);
    /* ramp the cell temperature up slowly (no rate fault) */
    while (r.t_cell < 60.0f) {
        r.t_cell += 1.0f;
        rig_run(&r, 1000u);
    }
    CHECK((r.app.faults & F_BATT_OVERTEMP) != 0u);
    CHECK(r.app.mode == TMS_MODE_SAFE);
    CHECK(r.app.hv_off_request);
    CHECK_NEAR(r.app.lim_dis_kw, 0.0, 1e-6);
    CHECK_NEAR(r.app.lim_chg_kw, 0.0, 1e-6);
    CHECK(r.app.u > 0.0f);
    /* SAFE is never left within the drive cycle */
    r.t_cell = 30.0f;
    rig_run(&r, 5000u);
    CHECK(r.app.mode == TMS_MODE_SAFE);
}

void test_app_derate_slew_rates(void);
void test_app_derate_slew_rates(void)
{
    rig_t r;
    rig_init(&r, CTRL_PID);
    rig_run(&r, 3000u);
    CHECK_NEAR(r.app.lim_chg_kw, 150.0, 1e-3);
    /* step to 50 degC (rate-limited path: 2 K steps) -> charge target 20 kW */
    while (r.t_cell < 50.0f) {
        r.t_cell += 1.5f;
        rig_tick(&r);
    }
    r.t_cell = 50.0f;
    const float before = r.app.lim_chg_kw;
    rig_tick(&r);
    CHECK(before - r.app.lim_chg_kw <= 10.0f + 1e-3f); /* <= 100 kW/s */
    rig_run(&r, 3000u);
    CHECK_NEAR(r.app.lim_chg_kw, 20.0, 0.5);
    /* cool back down: limit recovers at 20 kW/s */
    float t = 50.0f;
    while (t > 30.0f) {
        t -= 1.5f;
        r.t_cell = t;
        rig_tick(&r);
    }
    const float l0 = r.app.lim_chg_kw;
    rig_tick(&r);
    CHECK(r.app.lim_chg_kw - l0 <= 2.0f + 1e-3f);
}

void test_app_rate_fault(void);
void test_app_rate_fault(void)
{
    /* +-8 K per 100 ms is not a real pack. One jump is one bad sample; the
     * debounce needs 3 in a row, so use oscillating spikes. */
    rig_t q;
    rig_init(&q, CTRL_PID);
    rig_run(&q, 3000u);
    for (int i = 0; i < 4; i++) {
        q.t_cell += (i % 2 == 0) ? 8.0f : -8.0f; /* oscillating spikes */
        rig_tick(&q);
    }
    CHECK((q.app.faults & F_CELL_T_RATE) != 0u);
    CHECK(q.app.mode == TMS_MODE_DEGRADED);
}

void test_app_stuck_sensor(void);
void test_app_stuck_sensor(void)
{
    rig_t r;
    rig_init(&r, CTRL_PID);
    rig_run(&r, 3000u);
    for (int i = 0; i < 290; i++) {
        rig_tick(&r); /* identical value, 29 s */
    }
    CHECK((r.app.faults & F_CELL_T_STUCK) == 0u);
    for (int i = 0; i < 20; i++) {
        rig_tick(&r);
    }
    CHECK((r.app.faults & F_CELL_T_STUCK) != 0u);
    CHECK(r.app.mode == TMS_MODE_DEGRADED);
}

void test_app_out_of_range_sensor(void);
void test_app_out_of_range_sensor(void)
{
    rig_t r;
    rig_init(&r, CTRL_LQG);
    rig_run(&r, 3000u);
    r.t_cell = 150.0f;
    rig_run(&r, 400u);
    CHECK((r.app.faults & F_CELL_T_RANGE) != 0u);
    CHECK((r.app.faults & F_BATT_OVERTEMP) == 0u); /* implausible value is not trusted as hot */
    CHECK(r.app.mode == TMS_MODE_DEGRADED);
}

void test_app_plausibility(void);
void test_app_plausibility(void)
{
    rig_t r;
    rig_init(&r, CTRL_LQG);
    rig_run(&r, 3000u);
    r.t_cool = 0.0f; /* 32 vs 0 degC, > 25 K apart */
    rig_run(&r, 9000u);
    CHECK((r.app.faults & F_CELL_PLAUS) == 0u);
    rig_run(&r, 2000u);
    CHECK((r.app.faults & F_CELL_PLAUS) != 0u);
}

void test_app_pump_and_chiller_faults(void);
void test_app_pump_and_chiller_faults(void)
{
    rig_t r;
    rig_init(&r, CTRL_MPC);
    rig_run(&r, 3000u);
    r.chiller_fault = true;
    rig_run(&r, 2000u);
    CHECK((r.app.faults & F_CHILLER) != 0u);
    CHECK(r.app.mode == TMS_MODE_DEGRADED);
    CHECK(r.app.u <= 0.0f); /* no cooling request to a failed chiller */
    rig_t q;
    rig_init(&q, CTRL_MPC);
    rig_run(&q, 3000u);
    q.pump_fault = true;
    rig_run(&q, 2500u);
    CHECK((q.app.faults & F_PUMP_B) != 0u);
    CHECK_NEAR(q.app.lim_chg_kw, TMS_LIMP_CHG_KW, 1e-3);
}

void test_app_vcu_loss_uses_default_setpoint(void);
void test_app_vcu_loss_uses_default_setpoint(void)
{
    rig_t r;
    rig_init(&r, CTRL_PID);
    r.setpoint = 22.0f;
    rig_run(&r, 3000u);
    CHECK_NEAR(r.app.setpoint, 22.0, 1e-4);
    r.send_req = false;
    rig_run(&r, 5000u);
    CHECK((r.app.faults & F_VCU_COMM) != 0u);
    CHECK_NEAR(r.app.setpoint, TMS_DEFAULT_SP_DRIVE, 1e-4);
    CHECK(r.app.mode == TMS_MODE_NORMAL); /* not a degrading fault */
}

void test_app_motor_derate(void);
void test_app_motor_derate(void)
{
    rig_t r;
    rig_init(&r, CTRL_PID);
    r.t_motor = 155.0f;
    rig_run(&r, 10000u);
    CHECK_NEAR(r.app.motor_frac, 0.6, 0.01);
    r.send_mcu = false;
    rig_run(&r, 2000u);
    CHECK(r.app.mode == TMS_MODE_DEGRADED);
    CHECK_NEAR(r.app.fan, 1.0, 1e-6);
}
