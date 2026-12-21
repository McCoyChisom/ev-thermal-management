/* test_ctrl.c - controllers, Kalman filter, MPC solver, derating tables. */
#include <string.h>

#include "controller.h"
#include "tms_app.h"
#include "tms_gains_gen.h"
#include "test.h"

static ctrl_in_t mk_in(float tb, float tcb, float r, float lo, float hi)
{
    ctrl_in_t in = {.t_b = tb, .t_cb = tcb, .r = r, .mdot_b = 0.15f, .u_lo = lo, .u_hi = hi};
    return in;
}

void test_ctrl_names(void);
void test_ctrl_names(void)
{
    ctrl_id_t id;
    CHECK(ctrl_parse("pid", &id) == 0 && id == CTRL_PID);
    CHECK(ctrl_parse("gspid", &id) == 0 && id == CTRL_GSPID);
    CHECK(ctrl_parse("lqg", &id) == 0 && id == CTRL_LQG);
    CHECK(ctrl_parse("mpc", &id) == 0 && id == CTRL_MPC);
    CHECK(ctrl_parse("bang-bang", &id) != 0);
}

void test_all_controllers_cool_when_hot_and_respect_limits(void);
void test_all_controllers_cool_when_hot_and_respect_limits(void)
{
    const ctrl_id_t ids[] = {CTRL_PID, CTRL_GSPID, CTRL_LQG, CTRL_MPC};
    for (int i = 0; i < 4; i++) {
        ctrl_t c;
        ctrl_init(&c, ids[i], 36.0f, 30.0f, 0.0f);
        float u = 0.0f;
        for (int k = 0; k < 10; k++) {
            ctrl_in_t in = mk_in(36.0f, 30.0f, 30.0f, -5000.0f, 3000.0f);
            u = ctrl_step(&c, &in);
            CHECK(u >= -5000.0f && u <= 3000.0f);
            ctrl_track(&c, &in, u);
        }
        CHECK(u > 1000.0f); /* hot pack -> cooling */
        ctrl_init(&c, ids[i], 5.0f, 5.0f, 0.0f);
        for (int k = 0; k < 10; k++) {
            ctrl_in_t in = mk_in(5.0f, 5.0f, 15.0f, -2000.0f, 7000.0f);
            u = ctrl_step(&c, &in);
            CHECK(u >= -2000.0f && u <= 7000.0f);
            ctrl_track(&c, &in, u);
        }
        CHECK(u < -500.0f); /* cold pack -> heating */
    }
}

void test_pid_anti_windup(void);
void test_pid_anti_windup(void)
{
    /* Saturate for 30 min with a large error, then reverse the error: with
     * back-calculation the output must leave the upper limit within a few
     * periods instead of unwinding a huge integral. */
    ctrl_t c;
    ctrl_init(&c, CTRL_PID, 40.0f, 30.0f, 0.0f);
    for (int k = 0; k < 1800; k++) {
        ctrl_in_t in = mk_in(40.0f, 30.0f, 30.0f, -5000.0f, 2000.0f);
        const float u = ctrl_step(&c, &in);
        ctrl_track(&c, &in, u);
    }
    int k_leave = -1;
    for (int k = 0; k < 120; k++) {
        ctrl_in_t in = mk_in(29.0f, 25.0f, 30.0f, -5000.0f, 2000.0f);
        const float u = ctrl_step(&c, &in);
        ctrl_track(&c, &in, u);
        if (u < 1999.0f && k_leave < 0) {
            k_leave = k;
        }
    }
    CHECK(k_leave >= 0 && k_leave <= 30);
}

void test_gs_interp(void);
void test_gs_interp(void)
{
    const float xs[3] = {0.0f, 1.0f, 2.0f};
    const float ys[3] = {10.0f, 20.0f, 0.0f};
    CHECK_NEAR(gs_interp(xs, ys, 3, -5.0f), 10.0, 1e-6);
    CHECK_NEAR(gs_interp(xs, ys, 3, 0.5f), 15.0, 1e-6);
    CHECK_NEAR(gs_interp(xs, ys, 3, 1.5f), 10.0, 1e-6);
    CHECK_NEAR(gs_interp(xs, ys, 3, 9.0f), 0.0, 1e-6);
    /* generated table: gain rises with pump flow (shorter lag) */
    CHECK(GS_KC[GS_N - 1] > GS_KC[0]);
    CHECK(GS_TI[GS_N - 1] < GS_TI[0]);
}

void test_kalman_estimates_heat_load(void);
void test_kalman_estimates_heat_load(void)
{
    /* Feed the filter outputs of its own model with a constant 2 kW heat
     * into the pack: the disturbance estimate must converge to it. */
    kf_t truth, kf;
    kf_init(&truth, 30.0f, 30.0f);
    kf_init(&kf, 30.0f, 30.0f);
    truth.x[3] = 2000.0f;
    for (int k = 0; k < 2000; k++) {
        kf_update(&kf, truth.x[0], truth.x[1]);
        kf_predict(&kf, 1500.0f);
        kf_predict(&truth, 1500.0f);
    }
    CHECK_NEAR(kf.x[0], truth.x[0], 0.01);
    CHECK_NEAR(kf.x[1], truth.x[1], 0.01);
    CHECK_NEAR(kf.x[3] + kf.x[4], 2000.0, 60.0); /* split between nodes is weakly observable */
}

void test_steady_state_target(void);
void test_steady_state_target(void)
{
    /* With d_b = 3 kW into the pack, holding T_b at r needs us = 3 kW of
     * cooling minus the ambient terms folded into the same model. */
    kf_t kf;
    kf_init(&kf, 30.0f, 30.0f);
    kf.x[3] = 3000.0f;
    kf.x[4] = 0.0f;
    float xs[3];
    float us;
    tgt_steady_state(&kf, 28.0f, xs, &us);
    CHECK_NEAR(xs[0], 28.0, 1e-3);
    /* plant model in deviation form has no ambient term: Q_act = us at rest */
    CHECK_NEAR(xs[2], us, 1.0);
    /* Energy balance at rest. The linear model measures temperatures from
     * 0 degC, so the leakage terms appear explicitly:
     * us = d_b + d_c - UA_pack_amb * T_b - UA_cool_amb * T_cb. */
    CHECK_NEAR(us, 3000.0 - 15.0 * xs[0] - 10.0 * xs[1], 1.0);
    CHECK(xs[1] < xs[0]); /* coolant colder than the pack while cooling */
}

void test_mpc_solver_box_and_optimality(void);
void test_mpc_solver_box_and_optimality(void)
{
    float f[MPC_N];
    float u[MPC_N];
    /* Unconstrained case: solution of H u = -f for f = -H * 1000 is u = 1000 */
    for (int i = 0; i < MPC_N; i++) {
        float s = 0.0f;
        for (int j = 0; j < MPC_N; j++) {
            s += MPC_H[i][j] * 1000.0f;
        }
        f[i] = -s;
        u[i] = 0.0f;
    }
    (void)mpc_solve(f, -1e6f, 1e6f, u, MPC_ITERS);
    for (int i = 0; i < MPC_N; i++) {
        CHECK_NEAR(u[i], 1000.0, 5.0);
    }
    /* Box active: optimum clipped to the upper bound everywhere */
    for (int i = 0; i < MPC_N; i++) {
        u[i] = 0.0f;
    }
    (void)mpc_solve(f, -500.0f, 600.0f, u, MPC_ITERS);
    for (int i = 0; i < MPC_N; i++) {
        CHECK(u[i] >= -500.0f && u[i] <= 600.0f);
    }
    CHECK_NEAR(u[0], 600.0, 1.0);
}

void test_derate_tables(void);
void test_derate_tables(void)
{
    CHECK_NEAR(derate_batt_dis_kw(25.0f), 160.0, 1e-3);
    CHECK_NEAR(derate_batt_dis_kw(47.5f), 140.0, 1e-3);
    CHECK_NEAR(derate_batt_dis_kw(60.0f), 0.0, 1e-3);
    CHECK_NEAR(derate_batt_dis_kw(80.0f), 0.0, 1e-3);
    CHECK_NEAR(derate_batt_dis_kw(-30.0f), 30.0, 1e-3);
    CHECK_NEAR(derate_batt_chg_kw(-10.0f), 0.0, 1e-3);   /* no charging below -10 */
    CHECK_NEAR(derate_batt_chg_kw(30.0f), 150.0, 1e-3);
    CHECK_NEAR(derate_batt_chg_kw(42.5f), 115.0, 1e-3);
    CHECK_NEAR(derate_batt_chg_kw(55.0f), 0.0, 1e-3);
    CHECK_NEAR(derate_motor_frac(100.0f), 1.0, 1e-6);
    CHECK_NEAR(derate_motor_frac(155.0f), 0.6, 1e-6);
    CHECK_NEAR(derate_motor_frac(180.0f), 0.0, 1e-6);
    /* monotonic above 15 degC: hotter never gives more power */
    float prev = 1e9f;
    for (float t = 15.0f; t < 70.0f; t += 0.5f) {
        const float v = derate_batt_chg_kw(t);
        CHECK(v <= prev + 1e-4f);
        prev = v;
    }
}

void test_slew(void);
void test_slew(void)
{
    CHECK_NEAR(slew(100.0f, 0.0f, 20.0f, 100.0f, 0.1f), 90.0, 1e-4);
    CHECK_NEAR(slew(0.0f, 100.0f, 20.0f, 100.0f, 0.1f), 2.0, 1e-4);
    CHECK_NEAR(slew(50.0f, 50.5f, 20.0f, 100.0f, 0.1f), 50.5, 1e-4);
}

void test_chiller_capacity_estimate(void);
void test_chiller_capacity_estimate(void)
{
    CHECK_NEAR(chiller_capacity_est(30.0f, 0.3f, 25.0f), 7000.0, 1e-2);
    CHECK_NEAR(chiller_capacity_est(30.0f, 0.3f, 45.0f), 7000.0 * 0.8, 1e-2);
    /* low flow: coolant-side limit 0.8 * 0.03 * 3500 * 28 = 2352 W */
    CHECK_NEAR(chiller_capacity_est(30.0f, 0.03f, 25.0f), 2352.0, 0.5);
    CHECK_NEAR(chiller_capacity_est(1.0f, 0.3f, 25.0f), 0.0, 1e-6);
}
