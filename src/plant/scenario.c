/* scenario.c - synthetic cycles. These are made-up profiles chosen to stress
 * the thermal system; they are not regulatory drive cycles. */
#include "scenario.h"

#include <math.h>
#include <string.h>

#include "plant_params_gen.h"

static const scenario_t k_scenarios[] = {
    {"urban_hot", "Stop-and-go city driving, 35 degC ambient", SC_DRIVE_SPEED, 2400.0, 35.0, 35.0, 0.8, 30.0, FI_NONE, 0.0, 0.0},
    {"highway_hot", "130 km/h with 100 kW bursts, 40 degC ambient (chiller capacity falls)", SC_DRIVE_SPEED, 2400.0, 40.0, 38.0, 0.9, 30.0, FI_NONE, 0.0, 0.0},
    {"track_hot", "Repeated hard laps (140 kW bursts, 60 kW regen), 35 degC", SC_DRIVE_POWER, 1800.0, 35.0, 32.0, 0.9, 30.0, FI_NONE, 0.0, 0.0},
    {"fast_charge_hot", "150 kW DC fast charge from 10 % SOC, 38 degC ambient, pack at 40 degC after a drive", SC_CHARGE, 2400.0, 38.0, 40.0, 0.10, 25.0, FI_NONE, 0.0, 0.0},
    {"sp_steps", "Setpoint steps 30 / 26 degC every 600 s under track load, 25 degC ambient", SC_DRIVE_POWER, 2400.0, 25.0, 30.0, 0.8, 30.0, FI_NONE, 0.0, 600.0},
    {"cold_urban", "City driving at -10 degC from a cold-soaked pack (heater)", SC_DRIVE_SPEED, 2400.0, -10.0, -10.0, 0.8, 15.0, FI_NONE, 0.0, 0.0},
    /* fault-injection runs (not part of the controller ranking) */
    {"fault_pump", "track_hot with the battery pump failing at 600 s", SC_DRIVE_POWER, 1800.0, 35.0, 32.0, 0.9, 30.0, FI_PUMP_B_FAIL, 600.0, 0.0},
    {"fault_sensor_stuck", "track_hot with the max-cell sensor frozen at 600 s", SC_DRIVE_POWER, 1800.0, 35.0, 32.0, 0.9, 30.0, FI_CELL_SENSOR_STUCK, 600.0, 0.0},
    {"fault_sensor_oor", "track_hot with the max-cell sensor out of range at 600 s", SC_DRIVE_POWER, 1800.0, 35.0, 32.0, 0.9, 30.0, FI_CELL_SENSOR_OOR, 600.0, 0.0},
    {"fault_can_loss", "track_hot with BMS_Thermal frames lost from 600 s", SC_DRIVE_POWER, 1800.0, 35.0, 32.0, 0.9, 30.0, FI_BMS_FRAME_LOSS, 600.0, 0.0},
    {"fault_can_crc", "track_hot with corrupted BMS_Thermal frames from 600 s", SC_DRIVE_POWER, 1800.0, 35.0, 32.0, 0.9, 30.0, FI_BMS_FRAME_CRC, 600.0, 0.0},
};

int scenario_count(void)
{
    return (int)(sizeof k_scenarios / sizeof k_scenarios[0]);
}

const scenario_t *scenario_get(int idx)
{
    return (idx >= 0 && idx < scenario_count()) ? &k_scenarios[idx] : NULL;
}

const scenario_t *scenario_find(const char *name)
{
    for (int i = 0; i < scenario_count(); i++) {
        if (strcmp(k_scenarios[i].name, name) == 0) {
            return &k_scenarios[i];
        }
    }
    return NULL;
}

double scenario_setpoint(const scenario_t *sc, double t)
{
    if (sc->sp_step_s > 0.0 && ((long)(t / sc->sp_step_s) % 2L) == 1L) {
        return sc->setpoint - 4.0;
    }
    return sc->setpoint;
}

/* Piecewise-linear speed profile over one block, (t, km/h) pairs. */
typedef struct {
    double t;
    double kmh;
} pt_t;

static const pt_t k_urban[] = {{0, 0},   {12, 50},  {50, 50},  {62, 0},   {80, 0},  {90, 30},
                               {110, 30}, {118, 0},  {130, 0},  {145, 60}, {190, 60}, {205, 0},
                               {220, 0}};
static const pt_t k_highway[] = {{0, 130}, {240, 130}, {250, 160}, {270, 160}, {280, 130}, {300, 130}};

static double profile(const pt_t *p, int n, double t, double *dvdt)
{
    const double period = p[n - 1].t;
    const double tt = fmod(t, period);
    for (int i = 1; i < n; i++) {
        if (tt <= p[i].t) {
            const double span = p[i].t - p[i - 1].t;
            const double a = (span > 0.0) ? (tt - p[i - 1].t) / span : 0.0;
            const double v0 = p[i - 1].kmh / 3.6;
            const double v1 = p[i].kmh / 3.6;
            *dvdt = (span > 0.0) ? (v1 - v0) / span : 0.0;
            return v0 + a * (v1 - v0);
        }
    }
    *dvdt = 0.0;
    return p[n - 1].kmh / 3.6;
}

static double wheel_power(double v, double a)
{
    const double f = PP_MASS * a + PP_MASS * PP_G * PP_CRR * ((v > 0.1) ? 1.0 : 0.0) +
                     0.5 * PP_RHO_AIR * PP_CDA * v * v;
    double p = f * v;
    if (p < -PP_REGEN_LIMIT) {
        p = -PP_REGEN_LIMIT;
    }
    return p;
}

void scenario_demand(const scenario_t *sc, double t, double soc, demand_t *d)
{
    d->v = 0.0;
    d->p_wheel = 0.0;
    d->p_charge = 0.0;
    double a = 0.0;
    if (sc->kind == SC_CHARGE) {
        /* CC phase to 80 % SOC, then a linear taper to 20 kW at 100 %. */
        double p = 150000.0;
        if (soc > 0.8) {
            p = 150000.0 - (soc - 0.8) / 0.2 * 130000.0;
        }
        d->p_charge = (soc >= 0.999) ? 0.0 : fmax(p, 20000.0);
        return;
    }
    if (sc->kind == SC_DRIVE_POWER) {
        /* 90 s lap: 12 s at 140 kW, 30 s at 35 kW, 8 s regen 60 kW, 40 s 25 kW. */
        const double tt = fmod(t, 90.0);
        d->v = 30.0;
        if (tt < 12.0) {
            d->p_wheel = 140000.0;
        } else if (tt < 42.0) {
            d->p_wheel = 35000.0;
        } else if (tt < 50.0) {
            d->p_wheel = -60000.0;
        } else {
            d->p_wheel = 25000.0;
        }
        return;
    }
    if (strcmp(sc->name, "highway_hot") == 0) {
        d->v = profile(k_highway, (int)(sizeof k_highway / sizeof k_highway[0]), t, &a);
    } else {
        d->v = profile(k_urban, (int)(sizeof k_urban / sizeof k_urban[0]), t, &a);
    }
    d->p_wheel = wheel_power(d->v, a);
}
