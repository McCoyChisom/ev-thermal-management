/* sil_run.c - software-in-the-loop runner, faster than real time.
 *
 * The ECU application (tms_app, the same code the RTOS build runs) and the
 * simulated vehicle (plantnode) exchange real CAN frames through the codec
 * every 100 ms: quantisation, counters and CRCs are all in the loop. Only the
 * transport (a socket) and the scheduler (OS tasks) are replaced by a loop.
 *
 *   sil_run [--scenario NAME|all|ranking] [--ctrl pid|gspid|lqg|mpc|all]
 *           [--outdir DIR] [--seed N] [--no-noise]
 *
 * Writes DIR/<scenario>_<ctrl>.csv (1 s samples) and DIR/summary.csv.
 */
#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#include "plant_params_gen.h"
#include "plantnode.h"
#include "tms_app.h"

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

typedef struct {
    double exec_max_us, exec_sum_us;
    long exec_n;
    unsigned faults;
    int final_mode;
    double first_fault_t;
    double safe_t;
    double degraded_t;
} run_info_t;

static int run(const scenario_t *sc, ctrl_id_t cid, const char *outdir, uint64_t seed, int noise,
               FILE *summary)
{
    static plantnode_t pn;
    static tms_app_t app;
    plantnode_init(&pn, sc, seed);
    pn.noise = noise != 0;
    tms_app_init(&app, cid);
    run_info_t ri = {0};
    ri.first_fault_t = -1.0;
    ri.safe_t = -1.0;
    ri.degraded_t = -1.0;

    char path[512];
    snprintf(path, sizeof path, "%s/%s_%s.csv", outdir, sc->name, ctrl_name(cid));
    FILE *csv = fopen(path, "w");
    if (csv == NULL) {
        fprintf(stderr, "cannot write %s: %s\n", path, strerror(errno));
        return -1;
    }
    fprintf(csv, "t,T_cell_true,T_b,T_cb,T_m,T_cm,T_cell_meas,setpoint,q_cmd,q_applied,chill_cap,mdot_b,mdot_m,fan,"
                 "p_wheel_req,p_wheel,p_batt,lim_dis_kw,lim_chg_kw,motor_frac,soc,mode,faults,p_thermal\n");

    const double dt = 0.1;
    const long steps = (long)(sc->duration_s / dt + 0.5);
    for (long k = 0; k < steps; k++) {
        const uint32_t now_ms = (uint32_t)(k * 100);
        /* vehicle -> ECU */
        can_frame_t fr[PN_MAX_TX];
        const int n = plantnode_tx(&pn, fr);
        float t_cell_meas = 0.0f;
        for (int i = 0; i < n; i++) {
            if (fr[i].id == TMS_CAN_ID_BMS_THERMAL) {
                bms_thermal_t b;
                uint8_t c;
                if (dec_bms_thermal(&fr[i], &b, &c) == CAN_OK) {
                    t_cell_meas = b.t_cell_max;
                }
            }
            tms_app_on_frame(&app, &fr[i], now_ms);
        }
        /* ECU tasks */
        tms_app_step_100ms(&app, now_ms);
        if (k % 10 == 0) {
            const uint64_t t0 = now_ns();
            tms_app_step_1s(&app, now_ms);
            const double us = (double)(now_ns() - t0) / 1000.0;
            app.exec_us = (uint32_t)us;
            if (us > ri.exec_max_us) {
                ri.exec_max_us = us;
            }
            ri.exec_sum_us += us;
            ri.exec_n++;
        }
        /* ECU -> vehicle */
        tms_command_t cmd;
        tms_limits_t lim;
        tms_status_t st;
        tms_app_outputs(&app, &cmd, &lim, &st);
        can_frame_t f_cmd, f_lim;
        enc_tms_command(&cmd, (uint8_t)k, &f_cmd);
        enc_tms_limits(&lim, (uint8_t)k, &f_lim);
        plantnode_on_frame(&pn, &f_cmd);
        plantnode_on_frame(&pn, &f_lim);

        if (app.faults != 0u && ri.first_fault_t < 0.0) {
            ri.first_fault_t = pn.t;
        }
        if (app.mode == TMS_MODE_DEGRADED && ri.degraded_t < 0.0) {
            ri.degraded_t = pn.t;
        }
        if (app.mode == TMS_MODE_SAFE && ri.safe_t < 0.0) {
            ri.safe_t = pn.t;
        }
        plantnode_step(&pn, dt);

        if (k % 10 == 0) {
            const double *x = pn.ps.x;
            fprintf(csv, "%.1f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.1f,%.1f,%.1f,%.1f,%.4f,%.4f,%.3f,%.0f,%.0f,%.0f,%.1f,%.1f,%.3f,%.4f,%d,%u,%.1f\n",
                    pn.t, x[PX_T_B] + PS_T_CELL_HOTSPOT, x[PX_T_B], x[PX_T_CB], x[PX_T_M], x[PX_T_CM], (double)t_cell_meas, scenario_setpoint(sc, pn.t),
                    pn.pin.q_cmd, pn.aux.q_applied, pn.aux.chill_cap, x[PX_MDOT_B], x[PX_MDOT_M], pn.pin.fan,
                    pn.p_wheel_req, pn.p_wheel, pn.p_batt, (double)lim.p_dis_max_kw, (double)lim.p_chg_max_kw,
                    (double)lim.motor_frac, x[PX_SOC], (int)app.mode, (unsigned)app.faults, pn.aux.p_thermal_elec);
        }
    }
    fclose(csv);
    ri.faults = app.faults;
    ri.final_mode = (int)app.mode;

    const pn_metrics_t *m = &pn.m;
    const double rms = (m->duration > 0.0) ? sqrt(m->t_err_sq / m->duration) : 0.0;
    const double rms_s = (m->settled_time > 0.0) ? sqrt(m->t_err_sq_settled / m->settled_time) : 0.0;
    fprintf(summary, "%s,%s,%.3f,%.3f,%.1f,%.2f,%.2f,%.0f,%.0f,%.3f,%.3f,%.3f,%.0f,%.0f,%.1f,%.1f,%.2f,%d,0x%04x,%.1f,%.1f,%.1f\n",
            sc->name, ctrl_name(cid), rms, rms_s, m->t_err_iae, m->t_b_max, m->t_b_min, m->time_over_5,
            m->time_over_45, m->e_thermal_j / 3.6e6, m->e_deficit_j / 3.6e6, m->e_charged_j / 3.6e6,
            m->t_soc80, m->time_derated, m->du_sum / 1000.0, ri.exec_max_us,
            (ri.exec_n > 0) ? ri.exec_sum_us / (double)ri.exec_n : 0.0, ri.final_mode, ri.faults,
            ri.first_fault_t, ri.degraded_t, ri.safe_t);
    printf("%-20s %-6s rms=%6.3f K  rms600=%6.3f  Tmax=%6.2f  Tmin=%6.2f  over+5=%5.0f s  E_th=%6.3f kWh  deficit=%6.3f kWh  "
           "soc80=%6.0f s  derated=%5.0f s  mode=%d faults=0x%04x  exec max %.1f us\n",
           sc->name, ctrl_name(cid), rms, rms_s, m->t_b_max, m->t_b_min, m->time_over_5, m->e_thermal_j / 3.6e6,
           m->e_deficit_j / 3.6e6, m->t_soc80, m->time_derated, ri.final_mode, ri.faults, ri.exec_max_us);
    return 0;
}

int main(int argc, char **argv)
{
    const char *sc_arg = "ranking";
    const char *ctrl_arg = "all";
    const char *outdir = "sil-out";
    uint64_t seed = 12345u;
    int noise = 1;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--scenario") == 0 && i + 1 < argc) {
            sc_arg = argv[++i];
        } else if (strcmp(argv[i], "--ctrl") == 0 && i + 1 < argc) {
            ctrl_arg = argv[++i];
        } else if (strcmp(argv[i], "--outdir") == 0 && i + 1 < argc) {
            outdir = argv[++i];
        } else if (strcmp(argv[i], "--seed") == 0 && i + 1 < argc) {
            seed = strtoull(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--no-noise") == 0) {
            noise = 0;
        } else if (strcmp(argv[i], "--list") == 0) {
            for (int s = 0; s < scenario_count(); s++) {
                printf("%-20s %s\n", scenario_get(s)->name, scenario_get(s)->description);
            }
            return 0;
        } else {
            fprintf(stderr, "usage: %s [--scenario NAME|all|ranking|faults] [--ctrl pid|gspid|lqg|mpc|all] "
                            "[--outdir DIR] [--seed N] [--no-noise] [--list]\n", argv[0]);
            return 2;
        }
    }
    (void)mkdir(outdir, 0755);
    char spath[512];
    snprintf(spath, sizeof spath, "%s/summary.csv", outdir);
    FILE *summary = fopen(spath, "w");
    if (summary == NULL) {
        fprintf(stderr, "cannot write %s\n", spath);
        return 1;
    }
    fprintf(summary, "scenario,ctrl,rms_K,rms_after600_K,iae_Ks,T_b_max,T_b_min,s_over_sp5,s_over_45,E_thermal_kWh,"
                     "E_deficit_kWh,E_charged_kWh,t_soc80_s,s_derated,du_total_kW,exec_max_us,exec_mean_us,"
                     "final_mode,faults,t_first_fault,t_degraded,t_safe\n");

    ctrl_id_t ctrls[4];
    int nc = 0;
    if (strcmp(ctrl_arg, "all") == 0) {
        ctrls[0] = CTRL_PID;
        ctrls[1] = CTRL_GSPID;
        ctrls[2] = CTRL_LQG;
        ctrls[3] = CTRL_MPC;
        nc = 4;
    } else if (ctrl_parse(ctrl_arg, &ctrls[0]) == 0) {
        nc = 1;
    } else {
        fprintf(stderr, "unknown controller %s\n", ctrl_arg);
        return 2;
    }
    int rc = 0;
    int ran = 0;
    for (int s = 0; s < scenario_count(); s++) {
        const scenario_t *sc = scenario_get(s);
        const int is_fault = sc->fault != FI_NONE;
        const int pick = strcmp(sc_arg, "all") == 0 || strcmp(sc_arg, sc->name) == 0 ||
                         (strcmp(sc_arg, "ranking") == 0 && !is_fault) ||
                         (strcmp(sc_arg, "faults") == 0 && is_fault);
        if (!pick) {
            continue;
        }
        for (int c = 0; c < nc; c++) {
            rc |= run(sc, ctrls[c], outdir, seed, noise, summary);
            ran++;
        }
    }
    fclose(summary);
    if (ran == 0) {
        fprintf(stderr, "no scenario matched %s\n", sc_arg);
        return 2;
    }
    return rc ? 1 : 0;
}
