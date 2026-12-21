/* scenario.h - synthetic drive and charge cycles for SIL (not WLTP/FTP data). */
#ifndef SCENARIO_H
#define SCENARIO_H

#include <stdbool.h>

typedef enum { SC_DRIVE_SPEED, SC_DRIVE_POWER, SC_CHARGE } scenario_kind_t;

typedef enum {
    FI_NONE = 0,
    FI_PUMP_B_FAIL,      /* battery pump stops delivering flow */
    FI_CELL_SENSOR_STUCK,/* BMS max-cell temperature freezes */
    FI_CELL_SENSOR_OOR,  /* BMS max-cell temperature reads out of range */
    FI_BMS_FRAME_LOSS,   /* BMS_Thermal stops arriving */
    FI_BMS_FRAME_CRC,    /* BMS_Thermal arrives with a bad CRC */
} fault_kind_t;

typedef struct {
    const char *name;
    const char *description;
    scenario_kind_t kind;
    double duration_s;
    double t_amb;
    double t_init;
    double soc0;
    double setpoint;     /* battery temperature target, degC */
    fault_kind_t fault;
    double fault_t_s;    /* when the fault is injected */
    double sp_step_s;    /* >0: setpoint alternates setpoint / setpoint - 4 K with this period */
} scenario_t;

typedef struct {
    double v;            /* m/s */
    double p_wheel;      /* requested wheel power, W (+traction, -regen) */
    double p_charge;     /* requested DC charge power, W (>= 0) */
} demand_t;

int scenario_count(void);
const scenario_t *scenario_get(int idx);
const scenario_t *scenario_find(const char *name);
double scenario_setpoint(const scenario_t *sc, double t);
void scenario_demand(const scenario_t *sc, double t, double soc, demand_t *d);

#endif
