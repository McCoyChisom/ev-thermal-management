/* plant_node_main.c - the simulated vehicle as its own real-time process.
 *
 *   plant-node [--bus udp:47000:1|socketcan:vcan0] [--scenario NAME]
 *              [--duration S] [--csv FILE] [--silent-after S]
 *
 * Every 100 ms: send BMS_Thermal, TMS_Sensors, MCU_Thermal, VCU_ThermalReq;
 * read TMS_Command / TMS_Limits; advance the plant by 0.1 s.
 * --silent-after S stops all transmissions at S seconds (ECU timeout test).
 */
#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "can_bus.h"
#include "plant_params_gen.h"
#include "plantnode.h"

static volatile sig_atomic_t g_run = 1;

static void on_signal(int sig)
{
    (void)sig;
    g_run = 0;
}

int main(int argc, char **argv)
{
    const char *bus_spec = "udp:47000:1";
    const char *sc_name = "track_hot";
    const char *csv_path = NULL;
    double duration = -1.0;
    double silent_after = -1.0;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--bus") == 0 && i + 1 < argc) {
            bus_spec = argv[++i];
        } else if (strcmp(argv[i], "--scenario") == 0 && i + 1 < argc) {
            sc_name = argv[++i];
        } else if (strcmp(argv[i], "--duration") == 0 && i + 1 < argc) {
            duration = atof(argv[++i]);
        } else if (strcmp(argv[i], "--csv") == 0 && i + 1 < argc) {
            csv_path = argv[++i];
        } else if (strcmp(argv[i], "--silent-after") == 0 && i + 1 < argc) {
            silent_after = atof(argv[++i]);
        } else {
            fprintf(stderr, "usage: %s [--bus SPEC] [--scenario NAME] [--duration S] [--csv FILE] "
                            "[--silent-after S]\n", argv[0]);
            return 2;
        }
    }
    const scenario_t *sc = scenario_find(sc_name);
    if (sc == NULL) {
        fprintf(stderr, "unknown scenario %s\n", sc_name);
        return 2;
    }
    if (duration <= 0.0) {
        duration = sc->duration_s;
    }
    can_bus_t *bus = can_bus_open(bus_spec);
    if (bus == NULL) {
        return 1;
    }
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    FILE *csv = NULL;
    if (csv_path != NULL) {
        csv = fopen(csv_path, "w");
        if (csv == NULL) {
            fprintf(stderr, "cannot write %s: %s\n", csv_path, strerror(errno));
            return 1;
        }
        fprintf(csv, "t,T_cell_true,T_cb,T_m,q_cmd,mdot_b,fan,lim_dis_kw,lim_chg_kw,mode,cmd_age_s\n");
    }
    static plantnode_t pn;
    plantnode_init(&pn, sc, 12345u);
    printf("plant-node: bus=%s scenario=%s duration=%.0f s\n", bus_spec, sc->name, duration);
    fflush(stdout);

    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    unsigned long k = 0;
    unsigned long rx = 0;
    while (g_run && pn.t < duration) {
        if (silent_after < 0.0 || pn.t < silent_after) {
            can_frame_t fr[PN_MAX_TX];
            const int n = plantnode_tx(&pn, fr);
            for (int i = 0; i < n; i++) {
                (void)can_bus_send(bus, &fr[i]);
            }
        }
        can_frame_t f;
        while (can_bus_recv(bus, &f) == 1) {
            plantnode_on_frame(&pn, &f);
            rx++;
        }
        plantnode_step(&pn, 0.1);
        if (csv != NULL && k % 10 == 0) {
            fprintf(csv, "%.1f,%.3f,%.3f,%.3f,%.1f,%.4f,%.3f,%.1f,%.1f,%u,%.2f\n", pn.t,
                    pn.ps.x[PX_T_B] + PS_T_CELL_HOTSPOT, pn.ps.x[PX_T_CB], pn.ps.x[PX_T_M], pn.pin.q_cmd,
                    pn.ps.x[PX_MDOT_B], pn.pin.fan, (double)pn.lim.p_dis_max_kw, (double)pn.lim.p_chg_max_kw,
                    (unsigned)pn.lim.mode, pn.cmd_age_s);
        }
        k++;
        next.tv_nsec += 100000000L;
        if (next.tv_nsec >= 1000000000L) {
            next.tv_nsec -= 1000000000L;
            next.tv_sec++;
        }
        while (clock_nanosleep(CLOCK_MONOTONIC, (int)TIMER_ABSTIME, &next, NULL) == EINTR && g_run) {
        }
    }
    printf("plant-node: done t=%.1f s, frames received %lu, T_cell max %.2f degC, last mode %u, "
           "hv_off_request %d\n", pn.t, rx, pn.m.t_b_max, (unsigned)pn.lim.mode, (int)pn.lim.hv_off_request);
    if (csv != NULL) {
        fclose(csv);
    }
    can_bus_close(bus);
    return 0;
}
