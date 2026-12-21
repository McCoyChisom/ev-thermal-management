/* controller.c - PID, gain-scheduled PID, LQG and MPC. See
 * docs/controller-design.md for the derivation of every gain used here. */
#include "controller.h"

#include <math.h>
#include <string.h>

#include "tms_gains_gen.h"

#if MPC_N > MPC_NMAX
#error "MPC_N exceeds MPC_NMAX"
#endif

/* Back-calculation anti-windup time constant (s). Short, because the MV is
 * rate limited and capacity limited much of the time. */
#define PID_TT 10.0f
/* Derivative time. Implemented but set to zero: with 0.05 K sensor noise and
 * 0.1 K CAN quantisation the D term only added chatter in SIL runs. */
#define PID_TD 0.0f
#define PID_DN 10.0f

static float clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

const char *ctrl_name(ctrl_id_t id)
{
    switch (id) {
    case CTRL_PID:
        return "pid";
    case CTRL_GSPID:
        return "gspid";
    case CTRL_LQG:
        return "lqg";
    case CTRL_MPC:
        return "mpc";
    default:
        return "?";
    }
}

int ctrl_parse(const char *s, ctrl_id_t *id)
{
    static const ctrl_id_t all[] = {CTRL_PID, CTRL_GSPID, CTRL_LQG, CTRL_MPC};
    for (unsigned i = 0; i < sizeof all / sizeof all[0]; i++) {
        if (strcmp(s, ctrl_name(all[i])) == 0) {
            *id = all[i];
            return 0;
        }
    }
    return -1;
}

float gs_interp(const float *xs, const float *ys, int n, float x)
{
    if (x <= xs[0]) {
        return ys[0];
    }
    for (int i = 1; i < n; i++) {
        if (x <= xs[i]) {
            const float a = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
            return ys[i - 1] + a * (ys[i] - ys[i - 1]);
        }
    }
    return ys[n - 1];
}

/* ------------------------------------------------------------------ PID */
static float pid_step(pid_state_t *p, float kc, float ti, const ctrl_in_t *in)
{
    /* e > 0 when the battery is too hot -> positive (cooling) MV */
    const float e = in->t_b - in->r;
    if (p->first) {
        p->y_prev = in->t_b;
        p->first = 0;
    }
    /* derivative on measurement, first-order filtered (inactive when TD=0) */
    float dterm = 0.0f;
    if (PID_TD > 0.0f) {
        const float tf = PID_TD / PID_DN;
        const float a = tf / (tf + TMS_TS_S);
        p->d_filt = a * p->d_filt + (1.0f - a) * (in->t_b - p->y_prev) / TMS_TS_S;
        dterm = kc * PID_TD * p->d_filt;
    }
    p->y_prev = in->t_b;
    p->integ += kc * TMS_TS_S / ti * e;
    p->u_unsat = kc * e + p->integ + dterm;
    return clampf(p->u_unsat, in->u_lo, in->u_hi);
}

static void pid_track(pid_state_t *p, float u_applied)
{
    p->integ += (TMS_TS_S / PID_TT) * (u_applied - p->u_unsat);
}

/* --------------------------------------------------------------- Kalman */
void kf_init(kf_t *kf, float t_b0, float t_cb0)
{
    /* Start from the measurements so the first innovations do not dump a
     * large false heat flow into the disturbance states. */
    memset(kf, 0, sizeof *kf);
    kf->x[0] = t_b0;
    kf->x[1] = t_cb0;
}

void kf_update(kf_t *kf, float y_tb, float y_tc)
{
    const float e0 = y_tb - kf->x[0];
    const float e1 = y_tc - kf->x[1];
    for (int i = 0; i < KF_NX; i++) {
        kf->x[i] += LQG_L[i][0] * e0 + LQG_L[i][1] * e1;
    }
}

void kf_predict(kf_t *kf, float u)
{
    float xn[KF_NX];
    for (int i = 0; i < KF_NX; i++) {
        float s = LQG_BD[i] * u;
        for (int j = 0; j < KF_NX; j++) {
            s += LQG_AD[i][j] * kf->x[j];
        }
        xn[i] = s;
    }
    memcpy(kf->x, xn, sizeof xn);
}

/* Steady state that holds T_b at r against the estimated disturbances:
 * [xs; us] = M [-d_b/C_b; -d_c/C_c; 0; r]. */
void tgt_steady_state(const kf_t *kf, float r, float xs[3], float *us)
{
    const float rhs[4] = {-kf->x[3] / TGT_CB, -kf->x[4] / TGT_CC, 0.0f, r};
    float out[4];
    for (int i = 0; i < 4; i++) {
        out[i] = 0.0f;
        for (int j = 0; j < 4; j++) {
            out[i] += TGT_M[i][j] * rhs[j];
        }
    }
    xs[0] = out[0];
    xs[1] = out[1];
    xs[2] = out[2];
    *us = out[3];
}

static float lqg_step(ctrl_t *c, const ctrl_in_t *in)
{
    kf_update(&c->kf, in->t_b, in->t_cb);
    float xs[3];
    float us;
    tgt_steady_state(&c->kf, in->r, xs, &us);
    float u = us;
    for (int i = 0; i < 3; i++) {
        u -= LQG_K[i] * (c->kf.x[i] - xs[i]);
    }
    return clampf(u, in->u_lo, in->u_hi);
}

/* ------------------------------------------------------------------ MPC */
/* Accelerated projected gradient (constant-momentum FISTA for a strongly
 * convex QP) on min 0.5 u'Hu + f'u, lo <= u <= hi. A fixed iteration count
 * gives a fixed, measurable run time. Returns the iterations run. */
int mpc_solve(const float *f, float lo, float hi, float *u, int iters)
{
    const float q = sqrtf(MPC_MU * MPC_INV_L);
    const float beta = (1.0f - q) / (1.0f + q);
    float y[MPC_N];
    float u_old[MPC_N];
    memcpy(y, u, sizeof y);
    memcpy(u_old, u, sizeof u_old);
    for (int it = 0; it < iters; it++) {
        for (int i = 0; i < MPC_N; i++) {
            float g = f[i];
            for (int j = 0; j < MPC_N; j++) {
                g += MPC_H[i][j] * y[j];
            }
            u[i] = clampf(y[i] - MPC_INV_L * g, lo, hi);
        }
        for (int i = 0; i < MPC_N; i++) {
            y[i] = u[i] + beta * (u[i] - u_old[i]);
            u_old[i] = u[i];
        }
    }
    return iters;
}

static float mpc_step(ctrl_t *c, const ctrl_in_t *in)
{
    kf_update(&c->kf, in->t_b, in->t_cb);
    mpc_state_t *m = &c->mpc;
    if (m->tick % MPC_DECIM == 0) {
        float xs[3];
        float us;
        tgt_steady_state(&c->kf, in->r, xs, &us);
        float f[MPC_N];
        for (int i = 0; i < MPC_N; i++) {
            float s = MPC_FR[i] * in->r + MPC_FUS[i] * us + MPC_FUP[i] * m->u_prev;
            for (int j = 0; j < KF_NX; j++) {
                s += MPC_FX[i][j] * c->kf.x[j];
            }
            for (int j = 0; j < 3; j++) {
                s += MPC_FXS[i][j] * xs[j];
            }
            f[i] = s;
        }
        /* warm start: shift last solution by one MPC step */
        for (int i = 0; i < MPC_N - 1; i++) {
            m->u_seq[i] = m->u_seq[i + 1];
        }
        for (int i = 0; i < MPC_N; i++) {
            m->u_seq[i] = clampf(m->u_seq[i], in->u_lo, in->u_hi);
        }
        m->iters_used = mpc_solve(f, in->u_lo, in->u_hi, m->u_seq, MPC_ITERS);
        m->u_hold = m->u_seq[0];
    }
    m->tick++;
    return clampf(m->u_hold, in->u_lo, in->u_hi);
}

/* --------------------------------------------------------------- public */
void ctrl_init(ctrl_t *c, ctrl_id_t id, float t_b0, float t_cb0, float u0)
{
    memset(c, 0, sizeof *c);
    c->id = id;
    c->pid.first = 1;
    c->pid.integ = u0;
    kf_init(&c->kf, t_b0, t_cb0);
    c->kf.x[2] = u0;
    for (int i = 0; i < MPC_N; i++) {
        c->mpc.u_seq[i] = u0;
    }
    c->mpc.u_hold = u0;
    c->mpc.u_prev = u0;
    c->last_u = u0;
}

float ctrl_step(ctrl_t *c, const ctrl_in_t *in)
{
    float u = 0.0f;
    switch (c->id) {
    case CTRL_PID:
        u = pid_step(&c->pid, PID_KC, PID_TI, in);
        break;
    case CTRL_GSPID: {
        const float kc = gs_interp(GS_MDOT, GS_KC, GS_N, in->mdot_b);
        const float ti = gs_interp(GS_MDOT, GS_TI, GS_N, in->mdot_b);
        u = pid_step(&c->pid, kc, ti, in);
        break;
    }
    case CTRL_LQG:
        u = lqg_step(c, in);
        break;
    case CTRL_MPC:
        u = mpc_step(c, in);
        break;
    default:
        u = 0.0f;
        break;
    }
    return u;
}

void ctrl_track(ctrl_t *c, const ctrl_in_t *in, float u_applied)
{
    (void)in;
    c->last_u = u_applied;
    switch (c->id) {
    case CTRL_PID:
    case CTRL_GSPID:
        pid_track(&c->pid, u_applied);
        break;
    case CTRL_LQG:
        kf_predict(&c->kf, u_applied);
        break;
    case CTRL_MPC:
        kf_predict(&c->kf, u_applied);
        c->mpc.u_prev = u_applied;
        break;
    default:
        break;
    }
}
