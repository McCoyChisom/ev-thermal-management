/* tms_ecu.h - ECU process: task set, CAN bus, command line. */
#ifndef TMS_ECU_H
#define TMS_ECU_H

#include "controller.h"

typedef struct {
    const char *bus;
    ctrl_id_t ctrl;
    unsigned duration_s; /* 0 = until stopped */
    int verbose;
} tms_ecu_cfg_t;

int tms_ecu_parse_args(int argc, char **argv, tms_ecu_cfg_t *cfg);
int tms_ecu_run(const tms_ecu_cfg_t *cfg);

#endif
