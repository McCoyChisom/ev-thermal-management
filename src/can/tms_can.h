/* tms_can.h - CAN messages of the thermal-management ECU (see docs/can-interface.md
 * and dbc/tms.dbc). Classic CAN, 8 data bytes, Intel (little-endian) byte order.
 * Every message ends with a 4-bit alive counter (byte 6, low nibble) and a
 * CRC-8 (byte 7, SAE J1850 polynomial 0x1D) over the CAN ID and bytes 0..6.
 */
#ifndef TMS_CAN_H
#define TMS_CAN_H

#include <stdbool.h>
#include <stdint.h>

#define TMS_CAN_ID_VCU_REQ 0x110u
#define TMS_CAN_ID_BMS_THERMAL 0x120u
#define TMS_CAN_ID_TMS_SENSORS 0x121u
#define TMS_CAN_ID_MCU_THERMAL 0x122u
#define TMS_CAN_ID_TMS_COMMAND 0x300u
#define TMS_CAN_ID_TMS_LIMITS 0x301u
#define TMS_CAN_ID_TMS_STATUS 0x302u

typedef struct {
    uint32_t id;
    uint8_t dlc;
    uint8_t data[8];
} can_frame_t;

typedef enum { CAN_OK = 0, CAN_ERR_ID, CAN_ERR_DLC, CAN_ERR_CRC, CAN_ERR_RANGE } can_status_t;

/* --- received by the TMS ECU --- */
typedef struct {
    float t_cell_max; /* degC, 0.1, offset -40 */
    float t_cell_min; /* degC, 1, offset -40 */
    float i_pack;     /* A, 0.1, +discharge */
    float soc;        /* %, 0.5 */
    bool bms_sensor_fault;
} bms_thermal_t;

typedef struct {
    float t_cool_b;   /* degC, 0.1, offset -40 */
    float t_cool_m;   /* degC, 0.1, offset -40 */
    float t_amb;      /* degC, 0.5, offset -40 */
    bool pump_b_fault;
    bool pump_m_fault;
    bool chiller_fault;
} tms_sensors_t;

typedef struct {
    float t_motor;    /* degC, 0.1, offset -40 */
    float t_inverter; /* degC, 0.1, offset -40 */
    float v_kmh;      /* km/h, 0.1 */
} mcu_thermal_t;

typedef struct {
    float setpoint;   /* degC, 0.5, offset -40 */
    uint8_t mode_req; /* 0 drive, 1 charge, 2 off */
    uint8_t ctrl_sel; /* 0 keep, 1 PID, 2 GS-PID, 3 LQG, 4 MPC (bench only) */
} vcu_req_t;

/* --- sent by the TMS ECU --- */
typedef struct {
    float q_cmd;      /* W, 1, signed: +cool -heat */
    float mdot_b;     /* kg/s, 0.002 */
    float mdot_m;     /* kg/s, 0.002 */
    float fan;        /* 0..1, 0.5 % */
    uint8_t mode;
} tms_command_t;

typedef struct {
    float p_dis_max_kw; /* 0.1 kW */
    float p_chg_max_kw; /* 0.1 kW */
    float motor_frac;   /* 0..1, 0.5 % */
    uint8_t mode;
    bool hv_off_request;
} tms_limits_t;

typedef struct {
    float t_target;     /* degC, 0.5, offset -40 */
    uint8_t ctrl_id;
    uint16_t faults;
    uint16_t exec_us;   /* last control-step execution time, us (saturating) */
} tms_status_t;

/* CRC-8 SAE J1850: poly 0x1D, init 0xFF, final XOR 0xFF (check "123456789" = 0x4B). */
uint8_t crc8_j1850(const uint8_t *buf, int n);
/* CRC over the 2 low bytes of the CAN ID (little-endian) then data[0..n-1]. */
uint8_t tms_crc8(uint32_t id, const uint8_t *data, int n);

void enc_bms_thermal(const bms_thermal_t *s, uint8_t ctr, can_frame_t *f);
void enc_tms_sensors(const tms_sensors_t *s, uint8_t ctr, can_frame_t *f);
void enc_mcu_thermal(const mcu_thermal_t *s, uint8_t ctr, can_frame_t *f);
void enc_vcu_req(const vcu_req_t *s, uint8_t ctr, can_frame_t *f);
void enc_tms_command(const tms_command_t *s, uint8_t ctr, can_frame_t *f);
void enc_tms_limits(const tms_limits_t *s, uint8_t ctr, can_frame_t *f);
void enc_tms_status(const tms_status_t *s, uint8_t ctr, can_frame_t *f);

/* Decoders check ID, DLC and CRC, and write *ctr with the alive counter. */
can_status_t dec_bms_thermal(const can_frame_t *f, bms_thermal_t *s, uint8_t *ctr);
can_status_t dec_tms_sensors(const can_frame_t *f, tms_sensors_t *s, uint8_t *ctr);
can_status_t dec_mcu_thermal(const can_frame_t *f, mcu_thermal_t *s, uint8_t *ctr);
can_status_t dec_vcu_req(const can_frame_t *f, vcu_req_t *s, uint8_t *ctr);
can_status_t dec_tms_command(const can_frame_t *f, tms_command_t *s, uint8_t *ctr);
can_status_t dec_tms_limits(const can_frame_t *f, tms_limits_t *s, uint8_t *ctr);
can_status_t dec_tms_status(const can_frame_t *f, tms_status_t *s, uint8_t *ctr);

/* Receive monitor: timeout and alive-counter supervision for one message. */
typedef enum { RXM_NEVER = 0, RXM_VALID, RXM_TIMEOUT, RXM_E2E_ERROR } rxm_state_t;

typedef struct {
    uint32_t timeout_ms;
    uint32_t last_ok_ms;
    uint8_t last_ctr;
    uint8_t bad_in_row;
    uint8_t good_in_row;
    bool seen;
    bool e2e_latched;
    uint32_t n_ok, n_bad_crc, n_bad_ctr, n_timeout;
    bool in_timeout;
} rx_monitor_t;

void rxm_init(rx_monitor_t *m, uint32_t timeout_ms);
/* Report a decoded frame; returns true if the frame's data may be used. */
bool rxm_on_frame(rx_monitor_t *m, can_status_t st, uint8_t ctr, uint32_t now_ms);
rxm_state_t rxm_state(rx_monitor_t *m, uint32_t now_ms);

#endif
