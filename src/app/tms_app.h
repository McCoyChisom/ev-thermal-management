/* tms_app.h - thermal-management ECU application: input supervision, fault
 * monitor, mode manager, controller, actuator scheduling and HV derating.
 * Pure logic: no I/O, no OS calls, no heap. The OS tasks in src/app/tms_ecu.c
 * and the SIL runner both drive it. See docs/functional-spec.md.
 */
#ifndef TMS_APP_H
#define TMS_APP_H

#include <stdbool.h>
#include <stdint.h>

#include "controller.h"
#include "tms_can.h"

typedef enum {
    TMS_MODE_OFF = 0,
    TMS_MODE_INIT = 1,
    TMS_MODE_NORMAL = 2,
    TMS_MODE_DEGRADED = 3,
    TMS_MODE_SAFE = 4,
} tms_mode_t;

/* Fault bits (TMS_Status.faults). */
#define F_CELL_T_RANGE 0x0001u
#define F_CELL_T_RATE 0x0002u
#define F_CELL_T_STUCK 0x0004u
#define F_COOL_T_RANGE 0x0008u
#define F_MOTOR_T_RANGE 0x0010u
#define F_BMS_TIMEOUT 0x0020u
#define F_BMS_E2E 0x0040u
#define F_SENS_COMM 0x0080u
#define F_MCU_COMM 0x0100u
#define F_PUMP_B 0x0200u
#define F_PUMP_M 0x0400u
#define F_CHILLER 0x0800u
#define F_BATT_OVERTEMP 0x1000u
#define F_MOTOR_OVERTEMP 0x2000u
#define F_VCU_COMM 0x4000u
#define F_CELL_PLAUS 0x8000u

/* Faults that remove the battery temperature feedback. */
#define F_MASK_NO_CELL_T (F_CELL_T_RANGE | F_CELL_T_RATE | F_CELL_T_STUCK | F_BMS_TIMEOUT | F_BMS_E2E | F_CELL_PLAUS)
/* Faults that take the system to DEGRADED. */
#define F_MASK_DEGRADED (F_MASK_NO_CELL_T | F_COOL_T_RANGE | F_SENS_COMM | F_PUMP_B | F_CHILLER | F_MOTOR_T_RANGE | F_MCU_COMM | F_PUMP_M)
/* Faults that take the system to SAFE. */
#define F_MASK_SAFE (F_BATT_OVERTEMP)

/* Thresholds (docs/functional-spec.md, section 5). */
#define TMS_T_CELL_MIN_VALID (-40.0f)
#define TMS_T_CELL_MAX_VALID (100.0f)
#define TMS_T_CELL_MAX_RATE (2.0f)        /* K per 100 ms */
#define TMS_STUCK_TIME_MS (30000u)        /* identical raw reading for 30 s */
#define TMS_PLAUS_DT (25.0f)              /* |T_cell - T_coolant| */
#define TMS_PLAUS_TIME_MS (10000u)
#define TMS_T_BATT_SAFE (58.0f)           /* SAFE above this */
#define TMS_T_MOTOR_OVER (175.0f)
#define TMS_DEBOUNCE_N (3u)               /* consecutive 100 ms samples */
#define TMS_DEFAULT_SP_DRIVE (30.0f)
#define TMS_DEFAULT_SP_CHARGE (25.0f)
#define TMS_LIMP_DIS_KW (40.0f)
#define TMS_LIMP_CHG_KW (0.0f)
#define TMS_DEGRADED_COOL_W (5000.0f)    /* max cooling without cell feedback */
#define TMS_FALLBACK_DT (6.0f)           /* coolant target below setpoint */
#define TMS_FALLBACK_KP (800.0f)         /* W per K of coolant error */
#define TMS_DERATE_UP_KW_S (20.0f)        /* recovery rate of limits */
#define TMS_DERATE_DOWN_KW_S (100.0f)     /* reduction rate of limits */

typedef struct {
    bms_thermal_t bms;
    tms_sensors_t sens;
    mcu_thermal_t mcu;
    vcu_req_t req;
    rx_monitor_t rx_bms, rx_sens, rx_mcu, rx_req;
} tms_rx_t;

typedef struct {
    tms_mode_t mode;
    uint16_t faults;       /* latched for the drive cycle */
    uint16_t faults_now;   /* present this sample (before latching) */
    uint8_t debounce[16];
    ctrl_t ctrl;
    ctrl_id_t ctrl_id;
    float setpoint;
    float u;               /* thermal MV applied, W */
    float mdot_b, mdot_m, fan;
    float fan_i;
    float lim_dis_kw, lim_chg_kw, motor_frac;
    bool hv_off_request;
    /* fault-monitor memory */
    float t_cell_prev;
    bool t_cell_prev_ok;
    uint32_t stuck_since_ms;
    float stuck_val;
    uint32_t plaus_since_ms;
    bool plaus_active;
    float t_cell_last_valid;
    uint32_t now_ms;
    uint32_t exec_us;
    bool started;
    tms_rx_t rx;
} tms_app_t;

void tms_app_init(tms_app_t *a, ctrl_id_t ctrl);
/* Feed every received CAN frame (any ID). */
void tms_app_on_frame(tms_app_t *a, const can_frame_t *f, uint32_t now_ms);
/* 100 ms: supervision, fault monitor, mode manager, derating. */
void tms_app_step_100ms(tms_app_t *a, uint32_t now_ms);
/* 1 s: temperature control and actuator scheduling. */
void tms_app_step_1s(tms_app_t *a, uint32_t now_ms);
void tms_app_outputs(const tms_app_t *a, tms_command_t *cmd, tms_limits_t *lim, tms_status_t *st);

/* Derating tables, exposed for unit tests. */
float derate_batt_dis_kw(float t_cell);
float derate_batt_chg_kw(float t_cell);
float derate_motor_frac(float t_motor);
float slew(float prev, float target, float up_per_s, float down_per_s, float dt);
float chiller_capacity_est(float t_cb, float mdot_b, float t_amb);

#endif
