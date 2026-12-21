/* tms_ecu_posix_main.c - tms-ecu on Linux / QNX (POSIX threads). */
#define _POSIX_C_SOURCE 200809L
#include <signal.h>
#include <string.h>

#include "os_port.h"
#include "tms_ecu.h"

static void on_signal(int sig)
{
    (void)sig;
    os_stop();
}

int main(int argc, char **argv)
{
    tms_ecu_cfg_t cfg;
    if (tms_ecu_parse_args(argc, argv, &cfg) != 0) {
        return 2;
    }
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    return tms_ecu_run(&cfg);
}
