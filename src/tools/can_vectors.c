/* can_vectors.c - print one encoded frame per message with known values,
 * for tests/check_dbc.py (C codec vs dbc/tms.dbc decoded by cantools). */
#include <stdio.h>

#include "tms_can.h"

static void out(const char *name, const can_frame_t *f)
{
    printf("%s %03X", name, (unsigned)f->id);
    for (int i = 0; i < 8; i++) {
        printf(" %02X", f->data[i]);
    }
    printf("\n");
}

int main(void)
{
    can_frame_t f;
    const vcu_req_t r = {.setpoint = 27.5f, .mode_req = 1u, .ctrl_sel = 3u};
    enc_vcu_req(&r, 5u, &f);
    out("VCU_ThermalReq", &f);
    const bms_thermal_t b = {.t_cell_max = 31.3f, .t_cell_min = 27.0f, .i_pack = -123.4f, .soc = 55.5f,
                             .bms_sensor_fault = true};
    enc_bms_thermal(&b, 6u, &f);
    out("BMS_Thermal", &f);
    const tms_sensors_t s = {.t_cool_b = 18.3f, .t_cool_m = 61.7f, .t_amb = -12.5f, .pump_b_fault = true,
                             .pump_m_fault = false, .chiller_fault = true};
    enc_tms_sensors(&s, 7u, &f);
    out("TMS_Sensors", &f);
    const mcu_thermal_t m = {.t_motor = 151.2f, .t_inverter = 88.8f, .v_kmh = 131.4f};
    enc_mcu_thermal(&m, 8u, &f);
    out("MCU_Thermal", &f);
    const tms_command_t c = {.q_cmd = -4321.0f, .mdot_b = 0.15f, .mdot_m = 0.3f, .fan = 0.555f, .mode = 3u};
    enc_tms_command(&c, 9u, &f);
    out("TMS_Command", &f);
    const tms_limits_t l = {.p_dis_max_kw = 123.4f, .p_chg_max_kw = 20.0f, .motor_frac = 0.4f, .mode = 4u,
                            .hv_off_request = true};
    enc_tms_limits(&l, 10u, &f);
    out("TMS_Limits", &f);
    const tms_status_t st = {.t_target = 25.0f, .ctrl_id = 4u, .faults = 0x8421u, .exec_us = 1234u};
    enc_tms_status(&st, 11u, &f);
    out("TMS_Status", &f);
    return 0;
}
