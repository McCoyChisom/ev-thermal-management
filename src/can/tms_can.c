/* tms_can.c - see tms_can.h and docs/can-interface.md */
#include "tms_can.h"

#include <math.h>
#include <string.h>

uint8_t crc8_j1850(const uint8_t *buf, int n)
{
    uint8_t crc = 0xFFu;
    for (int i = 0; i < n; i++) {
        crc ^= buf[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x1Du) : (uint8_t)(crc << 1);
        }
    }
    return (uint8_t)(crc ^ 0xFFu);
}

uint8_t tms_crc8(uint32_t id, const uint8_t *data, int n)
{
    uint8_t buf[2 + 8];
    buf[0] = (uint8_t)(id & 0xFFu);
    buf[1] = (uint8_t)((id >> 8) & 0xFFu);
    const int m = (n > 8) ? 8 : n;
    for (int i = 0; i < m; i++) {
        buf[2 + i] = data[i];
    }
    return crc8_j1850(buf, 2 + m);
}

/* ---- raw helpers: round to nearest raw step, saturate to the field ---- */
static uint16_t to_u16(float phys, float scale, float offset)
{
    const float raw = roundf((phys - offset) / scale);
    if (!(raw >= 0.0f)) { /* also catches NaN */
        return 0u;
    }
    return (raw > 65535.0f) ? 65535u : (uint16_t)raw;
}

static int16_t to_s16(float phys, float scale)
{
    float raw = roundf(phys / scale);
    if (raw != raw) {
        raw = 0.0f; /* NaN */
    }
    raw = fminf(fmaxf(raw, -32768.0f), 32767.0f);
    return (int16_t)raw;
}

static uint8_t to_u8(float phys, float scale, float offset)
{
    const float raw = roundf((phys - offset) / scale);
    if (!(raw >= 0.0f)) {
        return 0u;
    }
    return (raw > 255.0f) ? 255u : (uint8_t)raw;
}

static void put_u16(uint8_t *d, uint16_t v)
{
    d[0] = (uint8_t)(v & 0xFFu);
    d[1] = (uint8_t)(v >> 8);
}

static uint16_t get_u16(const uint8_t *d)
{
    return (uint16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
}

static void finish(uint32_t id, uint8_t ctr, can_frame_t *f)
{
    f->id = id;
    f->dlc = 8u;
    f->data[6] = (uint8_t)((f->data[6] & 0xF0u) | (ctr & 0x0Fu));
    f->data[7] = tms_crc8(id, f->data, 7);
}

static can_status_t check(const can_frame_t *f, uint32_t id, uint8_t *ctr)
{
    if (f->id != id) {
        return CAN_ERR_ID;
    }
    if (f->dlc != 8u) {
        return CAN_ERR_DLC;
    }
    if (tms_crc8(id, f->data, 7) != f->data[7]) {
        return CAN_ERR_CRC;
    }
    if (ctr != NULL) {
        *ctr = (uint8_t)(f->data[6] & 0x0Fu);
    }
    return CAN_OK;
}

#define T_SCALE 0.1f
#define T_OFFSET (-40.0f)

void enc_bms_thermal(const bms_thermal_t *s, uint8_t ctr, can_frame_t *f)
{
    memset(f->data, 0, sizeof f->data);
    put_u16(&f->data[0], to_u16(s->t_cell_max, T_SCALE, T_OFFSET));
    put_u16(&f->data[2], (uint16_t)to_s16(s->i_pack, 0.1f));
    f->data[4] = to_u8(s->soc, 0.5f, 0.0f);
    f->data[5] = to_u8(s->t_cell_min, 1.0f, T_OFFSET);
    f->data[6] = (uint8_t)(s->bms_sensor_fault ? 0x10u : 0x00u);
    finish(TMS_CAN_ID_BMS_THERMAL, ctr, f);
}

can_status_t dec_bms_thermal(const can_frame_t *f, bms_thermal_t *s, uint8_t *ctr)
{
    const can_status_t st = check(f, TMS_CAN_ID_BMS_THERMAL, ctr);
    if (st != CAN_OK) {
        return st;
    }
    s->t_cell_max = (float)get_u16(&f->data[0]) * T_SCALE + T_OFFSET;
    s->i_pack = (float)(int16_t)get_u16(&f->data[2]) * 0.1f;
    s->soc = (float)f->data[4] * 0.5f;
    s->t_cell_min = (float)f->data[5] + T_OFFSET;
    s->bms_sensor_fault = (f->data[6] & 0x10u) != 0u;
    return CAN_OK;
}

void enc_tms_sensors(const tms_sensors_t *s, uint8_t ctr, can_frame_t *f)
{
    memset(f->data, 0, sizeof f->data);
    put_u16(&f->data[0], to_u16(s->t_cool_b, T_SCALE, T_OFFSET));
    put_u16(&f->data[2], to_u16(s->t_cool_m, T_SCALE, T_OFFSET));
    f->data[4] = to_u8(s->t_amb, 0.5f, T_OFFSET);
    f->data[5] = (uint8_t)((s->pump_b_fault ? 1u : 0u) | (s->pump_m_fault ? 2u : 0u) |
                           (s->chiller_fault ? 4u : 0u));
    finish(TMS_CAN_ID_TMS_SENSORS, ctr, f);
}

can_status_t dec_tms_sensors(const can_frame_t *f, tms_sensors_t *s, uint8_t *ctr)
{
    const can_status_t st = check(f, TMS_CAN_ID_TMS_SENSORS, ctr);
    if (st != CAN_OK) {
        return st;
    }
    s->t_cool_b = (float)get_u16(&f->data[0]) * T_SCALE + T_OFFSET;
    s->t_cool_m = (float)get_u16(&f->data[2]) * T_SCALE + T_OFFSET;
    s->t_amb = (float)f->data[4] * 0.5f + T_OFFSET;
    s->pump_b_fault = (f->data[5] & 1u) != 0u;
    s->pump_m_fault = (f->data[5] & 2u) != 0u;
    s->chiller_fault = (f->data[5] & 4u) != 0u;
    return CAN_OK;
}

void enc_mcu_thermal(const mcu_thermal_t *s, uint8_t ctr, can_frame_t *f)
{
    memset(f->data, 0, sizeof f->data);
    put_u16(&f->data[0], to_u16(s->t_motor, T_SCALE, T_OFFSET));
    put_u16(&f->data[2], to_u16(s->t_inverter, T_SCALE, T_OFFSET));
    put_u16(&f->data[4], to_u16(s->v_kmh, 0.1f, 0.0f));
    finish(TMS_CAN_ID_MCU_THERMAL, ctr, f);
}

can_status_t dec_mcu_thermal(const can_frame_t *f, mcu_thermal_t *s, uint8_t *ctr)
{
    const can_status_t st = check(f, TMS_CAN_ID_MCU_THERMAL, ctr);
    if (st != CAN_OK) {
        return st;
    }
    s->t_motor = (float)get_u16(&f->data[0]) * T_SCALE + T_OFFSET;
    s->t_inverter = (float)get_u16(&f->data[2]) * T_SCALE + T_OFFSET;
    s->v_kmh = (float)get_u16(&f->data[4]) * 0.1f;
    return CAN_OK;
}

void enc_vcu_req(const vcu_req_t *s, uint8_t ctr, can_frame_t *f)
{
    memset(f->data, 0, sizeof f->data);
    f->data[0] = to_u8(s->setpoint, 0.5f, T_OFFSET);
    f->data[1] = s->mode_req;
    f->data[2] = s->ctrl_sel;
    finish(TMS_CAN_ID_VCU_REQ, ctr, f);
}

can_status_t dec_vcu_req(const can_frame_t *f, vcu_req_t *s, uint8_t *ctr)
{
    const can_status_t st = check(f, TMS_CAN_ID_VCU_REQ, ctr);
    if (st != CAN_OK) {
        return st;
    }
    if (f->data[1] > 2u || f->data[2] > 4u) {
        return CAN_ERR_RANGE;
    }
    s->setpoint = (float)f->data[0] * 0.5f + T_OFFSET;
    s->mode_req = f->data[1];
    s->ctrl_sel = f->data[2];
    return CAN_OK;
}

void enc_tms_command(const tms_command_t *s, uint8_t ctr, can_frame_t *f)
{
    memset(f->data, 0, sizeof f->data);
    put_u16(&f->data[0], (uint16_t)to_s16(s->q_cmd, 1.0f));
    f->data[2] = to_u8(s->mdot_b, 0.002f, 0.0f);
    f->data[3] = to_u8(s->mdot_m, 0.002f, 0.0f);
    f->data[4] = to_u8(s->fan * 100.0f, 0.5f, 0.0f);
    f->data[5] = (uint8_t)(s->mode & 0x0Fu);
    finish(TMS_CAN_ID_TMS_COMMAND, ctr, f);
}

can_status_t dec_tms_command(const can_frame_t *f, tms_command_t *s, uint8_t *ctr)
{
    const can_status_t st = check(f, TMS_CAN_ID_TMS_COMMAND, ctr);
    if (st != CAN_OK) {
        return st;
    }
    s->q_cmd = (float)(int16_t)get_u16(&f->data[0]);
    s->mdot_b = (float)f->data[2] * 0.002f;
    s->mdot_m = (float)f->data[3] * 0.002f;
    s->fan = (float)f->data[4] * 0.005f;
    s->mode = (uint8_t)(f->data[5] & 0x0Fu);
    return CAN_OK;
}

void enc_tms_limits(const tms_limits_t *s, uint8_t ctr, can_frame_t *f)
{
    memset(f->data, 0, sizeof f->data);
    put_u16(&f->data[0], to_u16(s->p_dis_max_kw, 0.1f, 0.0f));
    put_u16(&f->data[2], to_u16(s->p_chg_max_kw, 0.1f, 0.0f));
    f->data[4] = to_u8(s->motor_frac * 100.0f, 0.5f, 0.0f);
    f->data[5] = (uint8_t)((s->mode & 0x0Fu) | (s->hv_off_request ? 0x10u : 0x00u));
    finish(TMS_CAN_ID_TMS_LIMITS, ctr, f);
}

can_status_t dec_tms_limits(const can_frame_t *f, tms_limits_t *s, uint8_t *ctr)
{
    const can_status_t st = check(f, TMS_CAN_ID_TMS_LIMITS, ctr);
    if (st != CAN_OK) {
        return st;
    }
    s->p_dis_max_kw = (float)get_u16(&f->data[0]) * 0.1f;
    s->p_chg_max_kw = (float)get_u16(&f->data[2]) * 0.1f;
    s->motor_frac = (float)f->data[4] * 0.005f;
    s->mode = (uint8_t)(f->data[5] & 0x0Fu);
    s->hv_off_request = (f->data[5] & 0x10u) != 0u;
    return CAN_OK;
}

void enc_tms_status(const tms_status_t *s, uint8_t ctr, can_frame_t *f)
{
    memset(f->data, 0, sizeof f->data);
    f->data[0] = to_u8(s->t_target, 0.5f, T_OFFSET);
    f->data[1] = s->ctrl_id;
    put_u16(&f->data[2], s->faults);
    put_u16(&f->data[4], s->exec_us);
    finish(TMS_CAN_ID_TMS_STATUS, ctr, f);
}

can_status_t dec_tms_status(const can_frame_t *f, tms_status_t *s, uint8_t *ctr)
{
    const can_status_t st = check(f, TMS_CAN_ID_TMS_STATUS, ctr);
    if (st != CAN_OK) {
        return st;
    }
    s->t_target = (float)f->data[0] * 0.5f + T_OFFSET;
    s->ctrl_id = f->data[1];
    s->faults = get_u16(&f->data[2]);
    s->exec_us = get_u16(&f->data[4]);
    return CAN_OK;
}

/* ------------------------------------------------------------ rx monitor */
#define RXM_MAX_DELTA 2u    /* up to one lost frame between two good ones */
#define RXM_BAD_LIMIT 3u    /* consecutive bad frames before E2E error */
#define RXM_GOOD_TO_HEAL 5u /* consecutive good frames to clear E2E error */

void rxm_init(rx_monitor_t *m, uint32_t timeout_ms)
{
    memset(m, 0, sizeof *m);
    m->timeout_ms = timeout_ms;
}

static void rxm_bad(rx_monitor_t *m)
{
    m->good_in_row = 0u;
    if (m->bad_in_row < 255u) {
        m->bad_in_row++;
    }
    if (m->bad_in_row >= RXM_BAD_LIMIT) {
        m->e2e_latched = true;
    }
}

bool rxm_on_frame(rx_monitor_t *m, can_status_t st, uint8_t ctr, uint32_t now_ms)
{
    if (st != CAN_OK) {
        m->n_bad_crc++;
        rxm_bad(m);
        return false;
    }
    if (m->seen) {
        const uint8_t delta = (uint8_t)((ctr - m->last_ctr) & 0x0Fu);
        if (delta == 0u || delta > RXM_MAX_DELTA) {
            /* repeated frame or too many lost: re-synchronise, don't use it */
            m->last_ctr = ctr;
            m->n_bad_ctr++;
            rxm_bad(m);
            return false;
        }
    }
    m->last_ctr = ctr;
    m->seen = true;
    m->bad_in_row = 0u;
    if (m->good_in_row < 255u) {
        m->good_in_row++;
    }
    if (m->e2e_latched && m->good_in_row >= RXM_GOOD_TO_HEAL) {
        m->e2e_latched = false;
    }
    m->n_ok++;
    m->last_ok_ms = now_ms;
    return !m->e2e_latched;
}

rxm_state_t rxm_state(rx_monitor_t *m, uint32_t now_ms)
{
    if (m->n_ok == 0u && !m->e2e_latched) {
        return RXM_NEVER;
    }
    if (m->e2e_latched) {
        return RXM_E2E_ERROR;
    }
    if ((uint32_t)(now_ms - m->last_ok_ms) > m->timeout_ms) {
        if (!m->in_timeout) {
            m->n_timeout++;
            m->in_timeout = true;
        }
        return RXM_TIMEOUT;
    }
    m->in_timeout = false;
    return RXM_VALID;
}
