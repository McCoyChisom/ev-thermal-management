/* tms_ecu_freertos_main.c - tms-ecu on the FreeRTOS kernel (POSIX simulator
 * port). Stop it with --duration; the simulator port owns the signals. */
#include "tms_ecu.h"

int main(int argc, char **argv)
{
    tms_ecu_cfg_t cfg;
    if (tms_ecu_parse_args(argc, argv, &cfg) != 0) {
        return 2;
    }
    return tms_ecu_run(&cfg);
}
