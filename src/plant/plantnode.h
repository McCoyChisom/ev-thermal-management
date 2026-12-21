/* plantnode.h - the simulated vehicle around the TMS ECU: plant, drive cycle,
 * BMS / MCU / VCU / coolant-sensor CAN nodes and fault injection. SIL only. */
#ifndef PLANTNODE_H
#define PLANTNODE_H

#include <stdbool.h>
#include <stdint.h>

#include "plant.h"
#include "scenario.h"
#include "tms_can.h"

#define PN_MAX_TX 8

typedef struct {
    double t_err_iae;      /* integral |T_b - setpoint| dt, K s */
    double t_err_sq;       /* integral (T_b - setpoint)^2 dt */
    double t_err_sq_settled; /* same, from 600 s on */
    double settled_time;
    double t_b_max;        /* hottest cell (lumped + hot-spot), degC */
    double t_b_min;
    double time_over_5;    /* s with T_b > setpoint + 5 */
    double time_over_45;   /* s with T_b > 45 degC */
    double e_thermal_j;    /* electrical energy of the thermal system, J */
    double e_deficit_j;    /* traction energy refused by derating, J */
    double e_charged_j;    /* energy into the pack while charging, J */
    double du_sum;         /* total variation of the thermal command, W */
    double t_soc80;        /* time to reach 80 % SOC (charge runs), s; <0 = not reached */
    double time_derated;   /* s with any limit below the demand */
    double last_q_cmd;
    double duration;
    bool first_q;
} pn_metrics_t;

typedef struct {
    const scenario_t *sc;
    plant_state_t ps;
    plant_input_t pin;
    plant_aux_t aux;
    double t;
    uint64_t rng;
    /* last received from the ECU */
    tms_command_t cmd;
    tms_limits_t lim;
    double cmd_age_s;
    bool cmd_seen, lim_seen;
    uint8_t ctr[8];
    double p_wheel, p_wheel_req, p_batt;
    double stuck_value;
    bool stuck_set;
    pn_metrics_t m;
    bool noise;
} plantnode_t;

void plantnode_init(plantnode_t *pn, const scenario_t *sc, uint64_t seed);
/* Advance the plant by dt seconds (use 0.1). */
void plantnode_step(plantnode_t *pn, double dt);
/* Frames the vehicle sends at this instant (100 ms cycle). Returns count. */
int plantnode_tx(plantnode_t *pn, can_frame_t out[PN_MAX_TX]);
/* Frames from the ECU (TMS_Command, TMS_Limits); others ignored. */
void plantnode_on_frame(plantnode_t *pn, const can_frame_t *f);
bool plantnode_fault_active(const plantnode_t *pn);

#endif
