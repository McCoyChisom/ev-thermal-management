/* controller.h - battery-loop temperature controllers.
 *
 * All four controllers see the same inputs (measured max-cell temperature,
 * measured battery-loop coolant temperature, setpoint, pump flow command,
 * MV limits) and produce the same output: the thermal power command for the
 * chiller (+, cooling) or PTC heater (-, heating), in watts.
 * Single precision throughout, no heap, fixed run time.
 */
#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <stdint.h>

typedef enum { CTRL_PID = 1, CTRL_GSPID = 2, CTRL_LQG = 3, CTRL_MPC = 4 } ctrl_id_t;

#define KF_NX 5
#define MPC_NMAX 64

typedef struct {
    float t_b;    /* measured max-cell temperature, degC */
    float t_cb;   /* measured battery-loop coolant temperature, degC */
    float r;      /* battery temperature setpoint, degC */
    float mdot_b; /* battery pump flow command, kg/s (scheduling variable) */
    float u_lo;   /* MV limits for this step, W */
    float u_hi;
} ctrl_in_t;

typedef struct {
    float integ;   /* integral term in W (bumpless when gains change) */
    float d_filt;  /* filtered derivative of the measurement */
    float y_prev;
    float u_unsat;
    int first;
} pid_state_t;

typedef struct {
    float x[KF_NX]; /* [T_b, T_cb, Q_act, d_b, d_c] */
} kf_t;

typedef struct {
    float u_seq[MPC_NMAX];
    float u_hold;
    float u_prev;
    int tick;
    int iters_used;
} mpc_state_t;

typedef struct {
    ctrl_id_t id;
    pid_state_t pid;
    kf_t kf;
    mpc_state_t mpc;
    float last_u;
} ctrl_t;

const char *ctrl_name(ctrl_id_t id);
int ctrl_parse(const char *s, ctrl_id_t *id);

/* t_b0, t_cb0: first measured cell / coolant temperatures (estimator start);
 * u0: MV in use now (W). */
void ctrl_init(ctrl_t *c, ctrl_id_t id, float t_b0, float t_cb0, float u0);
/* Compute the MV for this period (already inside [u_lo, u_hi]). */
float ctrl_step(ctrl_t *c, const ctrl_in_t *in);
/* Report the MV actually applied after rate limiting (anti-windup, KF). */
void ctrl_track(ctrl_t *c, const ctrl_in_t *in, float u_applied);

/* Building blocks, exposed for unit tests. */
void kf_init(kf_t *kf, float t_b0, float t_cb0);
void kf_update(kf_t *kf, float y_tb, float y_tc);
void kf_predict(kf_t *kf, float u);
void tgt_steady_state(const kf_t *kf, float r, float xs[3], float *us);
float gs_interp(const float *xs, const float *ys, int n, float x);
int mpc_solve(const float *f, float lo, float hi, float *u, int iters);

#endif
