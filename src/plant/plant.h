/* plant.h - battery + e-motor coolant loop plant (double precision, SIL only).
 *
 * The equations match model/plant.py and simulink/build_tms_plant.m; see
 * docs/plant-model.md. The plant never runs on the target ECU.
 */
#ifndef PLANT_H
#define PLANT_H

#include <stdbool.h>

enum {
    PX_T_B = 0, /* battery, degC */
    PX_T_CB,    /* battery-loop coolant, degC */
    PX_Q_ACT,   /* actual chiller(+)/heater(-) power, W */
    PX_MDOT_B,  /* battery pump flow, kg/s */
    PX_T_M,     /* motor + inverter, degC */
    PX_T_CM,    /* motor-loop coolant, degC */
    PX_MDOT_M,  /* motor pump flow, kg/s */
    PX_SOC,     /* 0..1 */
    PX_N
};

typedef struct {
    double q_cmd;      /* W, +cool / -heat */
    double mdot_b_cmd; /* kg/s */
    double mdot_m_cmd; /* kg/s */
    double fan;        /* 0..1 */
    double p_batt;     /* W at the pack terminals, +discharge */
    double p_loss_m;   /* W of motor + inverter losses */
    double v;          /* vehicle speed, m/s */
    double t_amb;      /* degC */
    bool pump_b_failed; /* fault injection: pump delivers no flow */
} plant_input_t;

typedef struct {
    double x[PX_N];
} plant_state_t;

typedef struct {
    double q_gen;      /* battery Joule heat, W */
    double q_applied;  /* thermal power actually removed from coolant, W */
    double chill_cap;  /* present chiller capacity, W */
    double p_thermal_elec; /* electrical power drawn by the thermal system, W */
} plant_aux_t;

void plant_init(plant_state_t *s, double t_init, double soc);
void plant_deriv(const plant_state_t *s, const plant_input_t *u, double dx[PX_N]);
/* Advance by dt seconds with fixed RK4 (dt is split into <= 0.1 s steps). */
void plant_step(plant_state_t *s, const plant_input_t *u, double dt);
void plant_aux(const plant_state_t *s, const plant_input_t *u, plant_aux_t *aux);
double plant_r_pack(double t_b);
double plant_chiller_cap(double t_cb, double mdot_b, double t_amb);

#endif
