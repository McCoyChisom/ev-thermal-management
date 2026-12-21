/* tms_ecu.c - the ECU's task set on top of os_port and can_bus.
 *
 *   comm    10 ms  prio 9  drain CAN receive, hand frames to tms_app
 *   fast   100 ms  prio 8  supervision, faults, modes, derating; send
 *                          TMS_Command and TMS_Limits
 *   ctrl  1000 ms  prio 6  temperature control; send TMS_Status; log line
 *
 * One mutex guards tms_app (priority inheritance on POSIX, FreeRTOS mutexes
 * inherit by design).
 */
#include "tms_ecu.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "can_bus.h"
#include "os_port.h"
#include "tms_app.h"

static tms_app_t g_app;
static can_bus_t *g_bus;
static os_mutex_t *g_mx;
static uint32_t g_t0_ms;
static uint32_t g_duration_ms;
static uint8_t g_ctr_cmd, g_ctr_lim, g_ctr_st;
static uint32_t g_rx_frames, g_tx_errors;
static int g_verbose;

static uint32_t app_ms(void)
{
    return os_now_ms() - g_t0_ms;
}

static void task_comm(void *arg)
{
    (void)arg;
    can_frame_t f;
    int guard = 64; /* bound the work per period */
    while (guard-- > 0 && can_bus_recv(g_bus, &f) == 1) {
        os_mutex_lock(g_mx);
        tms_app_on_frame(&g_app, &f, app_ms());
        os_mutex_unlock(g_mx);
        g_rx_frames++;
    }
    if (g_duration_ms > 0u && app_ms() >= g_duration_ms) {
        os_stop();
    }
}

static void task_fast(void *arg)
{
    (void)arg;
    tms_command_t cmd;
    tms_limits_t lim;
    os_mutex_lock(g_mx);
    tms_app_step_100ms(&g_app, app_ms());
    tms_app_outputs(&g_app, &cmd, &lim, NULL);
    os_mutex_unlock(g_mx);
    can_frame_t f;
    enc_tms_command(&cmd, g_ctr_cmd++, &f);
    if (can_bus_send(g_bus, &f) < 0) {
        g_tx_errors++;
    }
    enc_tms_limits(&lim, g_ctr_lim++, &f);
    if (can_bus_send(g_bus, &f) < 0) {
        g_tx_errors++;
    }
}

static void task_ctrl(void *arg)
{
    (void)arg;
    tms_status_t st;
    tms_command_t cmd;
    tms_limits_t lim;
    os_mutex_lock(g_mx);
    const uint64_t t0 = os_now_us();
    tms_app_step_1s(&g_app, app_ms());
    g_app.exec_us = (uint32_t)(os_now_us() - t0);
    tms_app_outputs(&g_app, &cmd, &lim, &st);
    const float t_cell = g_app.rx.bms.t_cell_max;
    const int mode = (int)g_app.mode;
    os_mutex_unlock(g_mx);
    can_frame_t f;
    enc_tms_status(&st, g_ctr_st++, &f);
    if (can_bus_send(g_bus, &f) < 0) {
        g_tx_errors++;
    }
    if (g_verbose) {
        printf("t=%6.1f mode=%d ctrl=%s T_cell=%6.2f sp=%5.1f q=%7.0f W mdot_b=%.3f fan=%.2f "
               "dis=%6.1f chg=%6.1f kW faults=0x%04x exec=%u us rx=%u\n",
               (double)app_ms() / 1000.0, mode, ctrl_name(g_app.ctrl_id), (double)t_cell, (double)st.t_target,
               (double)cmd.q_cmd, (double)cmd.mdot_b, (double)cmd.fan, (double)lim.p_dis_max_kw,
               (double)lim.p_chg_max_kw, (unsigned)st.faults, (unsigned)g_app.exec_us, (unsigned)g_rx_frames);
        fflush(stdout);
    }
}

static os_task_t g_tasks[] = {
    {"comm", 10u, 9, task_comm, NULL, 0u, 0u, 0u},
    {"fast", 100u, 8, task_fast, NULL, 0u, 0u, 0u},
    {"ctrl", 1000u, 6, task_ctrl, NULL, 0u, 0u, 0u},
};

int tms_ecu_run(const tms_ecu_cfg_t *cfg)
{
    g_verbose = cfg->verbose;
    g_duration_ms = cfg->duration_s * 1000u;
    if (os_init() != 0) {
        return 1;
    }
    g_bus = can_bus_open(cfg->bus);
    if (g_bus == NULL) {
        return 1;
    }
    g_mx = os_mutex_create();
    if (g_mx == NULL) {
        can_bus_close(g_bus);
        return 1;
    }
    tms_app_init(&g_app, cfg->ctrl);
    g_t0_ms = os_now_ms();
    for (unsigned i = 0; i < sizeof g_tasks / sizeof g_tasks[0]; i++) {
        (void)os_task_add(&g_tasks[i]);
    }
    printf("tms-ecu: bus=%s ctrl=%s\n", cfg->bus, ctrl_name(cfg->ctrl));
    fflush(stdout);
    const int rc = os_run();
    printf("tms-ecu: stopped. rx=%u tx_err=%u final mode=%d faults=0x%04x\n", (unsigned)g_rx_frames,
           (unsigned)g_tx_errors, (int)g_app.mode, (unsigned)g_app.faults);
    for (unsigned i = 0; i < sizeof g_tasks / sizeof g_tasks[0]; i++) {
        printf("task %-5s period %4u ms runs %6u overruns %u max exec %u us\n", g_tasks[i].name,
               (unsigned)g_tasks[i].period_ms, (unsigned)g_tasks[i].runs, (unsigned)g_tasks[i].overruns,
               (unsigned)g_tasks[i].max_exec_us);
    }
    fflush(stdout);
    can_bus_close(g_bus);
    return rc;
}

int tms_ecu_parse_args(int argc, char **argv, tms_ecu_cfg_t *cfg)
{
    cfg->bus = "udp:47000:0";
    cfg->ctrl = CTRL_MPC;
    cfg->duration_s = 0u;
    cfg->verbose = 1;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--bus") == 0 && i + 1 < argc) {
            cfg->bus = argv[++i];
        } else if (strcmp(argv[i], "--ctrl") == 0 && i + 1 < argc) {
            if (ctrl_parse(argv[++i], &cfg->ctrl) != 0) {
                fprintf(stderr, "unknown controller %s\n", argv[i]);
                return -1;
            }
        } else if (strcmp(argv[i], "--duration") == 0 && i + 1 < argc) {
            char *end = NULL;
            const unsigned long d = strtoul(argv[++i], &end, 10);
            if (end == argv[i] || *end != '\0' || d > 1000000ul) {
                fprintf(stderr, "bad --duration %s\n", argv[i]);
                return -1;
            }
            cfg->duration_s = (unsigned)d;
        } else if (strcmp(argv[i], "--quiet") == 0) {
            cfg->verbose = 0;
        } else {
            fprintf(stderr, "usage: %s [--bus udp:47000:0|socketcan:vcan0] [--ctrl pid|gspid|lqg|mpc] "
                            "[--duration S] [--quiet]\n", argv[0]);
            return -1;
        }
    }
    return 0;
}
