/* test_can.c - codec, CRC, malformed frames, receive monitor. */
#include <string.h>

#include "tms_can.h"
#include "test.h"

void test_crc8_check_value(void);
void test_crc8_check_value(void)
{
    const uint8_t s[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc8_j1850(s, 9) == 0x4Bu); /* published SAE J1850 check value */
}

void test_bms_roundtrip_and_quantisation(void);
void test_bms_roundtrip_and_quantisation(void)
{
    bms_thermal_t in = {.t_cell_max = 31.26f, .t_cell_min = 27.4f, .i_pack = -375.04f, .soc = 55.3f,
                        .bms_sensor_fault = true};
    can_frame_t f;
    enc_bms_thermal(&in, 7u, &f);
    CHECK(f.id == TMS_CAN_ID_BMS_THERMAL);
    CHECK(f.dlc == 8u);
    /* little-endian raw: (31.26 + 40) / 0.1 = 712.6 -> 713 = 0x02C9 */
    CHECK(f.data[0] == 0xC9u && f.data[1] == 0x02u);
    bms_thermal_t out;
    uint8_t ctr = 99u;
    CHECK(dec_bms_thermal(&f, &out, &ctr) == CAN_OK);
    CHECK(ctr == 7u);
    CHECK_NEAR(out.t_cell_max, 31.3, 1e-4);
    CHECK_NEAR(out.t_cell_min, 27.0, 1e-4);
    CHECK_NEAR(out.i_pack, -375.0, 1e-3);
    CHECK_NEAR(out.soc, 55.5, 1e-4);
    CHECK(out.bms_sensor_fault);
}

void test_all_messages_roundtrip(void);
void test_all_messages_roundtrip(void)
{
    can_frame_t f;
    uint8_t c;
    tms_sensors_t s = {.t_cool_b = 18.3f, .t_cool_m = 61.7f, .t_amb = -12.5f, .pump_b_fault = true,
                       .pump_m_fault = false, .chiller_fault = true};
    tms_sensors_t s2;
    enc_tms_sensors(&s, 1u, &f);
    CHECK(dec_tms_sensors(&f, &s2, &c) == CAN_OK);
    CHECK_NEAR(s2.t_cool_b, 18.3, 0.051);
    CHECK_NEAR(s2.t_amb, -12.5, 0.26);
    CHECK(s2.pump_b_fault && !s2.pump_m_fault && s2.chiller_fault);

    mcu_thermal_t m = {.t_motor = 151.2f, .t_inverter = 88.8f, .v_kmh = 131.4f};
    mcu_thermal_t m2;
    enc_mcu_thermal(&m, 2u, &f);
    CHECK(dec_mcu_thermal(&f, &m2, &c) == CAN_OK);
    CHECK_NEAR(m2.t_motor, 151.2, 0.051);
    CHECK_NEAR(m2.v_kmh, 131.4, 0.051);

    tms_command_t k = {.q_cmd = -4321.4f, .mdot_b = 0.1514f, .mdot_m = 0.3f, .fan = 0.555f, .mode = 3u};
    tms_command_t k2;
    enc_tms_command(&k, 3u, &f);
    CHECK(dec_tms_command(&f, &k2, &c) == CAN_OK);
    CHECK_NEAR(k2.q_cmd, -4321.0, 0.5);
    CHECK_NEAR(k2.mdot_b, 0.152, 0.0011);
    CHECK_NEAR(k2.fan, 0.555, 0.0026);
    CHECK(k2.mode == 3u);

    tms_limits_t l = {.p_dis_max_kw = 123.45f, .p_chg_max_kw = 0.0f, .motor_frac = 0.4f, .mode = 4u,
                      .hv_off_request = true};
    tms_limits_t l2;
    enc_tms_limits(&l, 4u, &f);
    CHECK(dec_tms_limits(&f, &l2, &c) == CAN_OK);
    CHECK_NEAR(l2.p_dis_max_kw, 123.5, 0.051);
    CHECK(l2.hv_off_request && l2.mode == 4u);

    tms_status_t st = {.t_target = 25.0f, .ctrl_id = 4u, .faults = 0x8421u, .exec_us = 1234u};
    tms_status_t st2;
    enc_tms_status(&st, 5u, &f);
    CHECK(dec_tms_status(&f, &st2, &c) == CAN_OK);
    CHECK(st2.faults == 0x8421u && st2.exec_us == 1234u && st2.ctrl_id == 4u);
    CHECK_NEAR(st2.t_target, 25.0, 1e-4);

    vcu_req_t r = {.setpoint = 27.5f, .mode_req = 1u, .ctrl_sel = 2u};
    vcu_req_t r2;
    enc_vcu_req(&r, 6u, &f);
    CHECK(dec_vcu_req(&f, &r2, &c) == CAN_OK);
    CHECK_NEAR(r2.setpoint, 27.5, 1e-4);
    CHECK(r2.mode_req == 1u && r2.ctrl_sel == 2u && c == 6u);
}

void test_saturation_and_nan(void);
void test_saturation_and_nan(void)
{
    can_frame_t f;
    uint8_t c;
    bms_thermal_t in = {.t_cell_max = 9000.0f, .t_cell_min = -99.0f, .i_pack = 1e6f, .soc = 200.0f};
    enc_bms_thermal(&in, 0u, &f);
    bms_thermal_t out;
    CHECK(dec_bms_thermal(&f, &out, &c) == CAN_OK);
    CHECK_NEAR(out.t_cell_max, 65535 * 0.1 - 40.0, 0.01); /* saturates, does not wrap */
    CHECK_NEAR(out.t_cell_min, -40.0, 1e-4);
    CHECK_NEAR(out.i_pack, 3276.7, 0.01);
    CHECK_NEAR(out.soc, 127.5, 1e-4); /* raw 400 saturates at 255 */
    tms_command_t k = {.q_cmd = NAN, .mdot_b = NAN, .mdot_m = -1.0f, .fan = 3.0f};
    enc_tms_command(&k, 0u, &f);
    tms_command_t k2;
    CHECK(dec_tms_command(&f, &k2, &c) == CAN_OK);
    CHECK_NEAR(k2.q_cmd, 0.0, 1e-6);  /* NaN encodes as 0 W, never as a random value */
    CHECK_NEAR(k2.mdot_b, 0.0, 1e-6);
    CHECK_NEAR(k2.mdot_m, 0.0, 1e-6);
}

void test_malformed_frames(void);
void test_malformed_frames(void)
{
    can_frame_t f;
    uint8_t c;
    bms_thermal_t b = {.t_cell_max = 30.0f};
    bms_thermal_t out;
    enc_bms_thermal(&b, 1u, &f);
    can_frame_t g = f;
    g.data[0] ^= 0x01u;
    CHECK(dec_bms_thermal(&g, &out, &c) == CAN_ERR_CRC);
    g = f;
    g.dlc = 7u;
    CHECK(dec_bms_thermal(&g, &out, &c) == CAN_ERR_DLC);
    g = f;
    g.id = TMS_CAN_ID_TMS_SENSORS; /* right payload, wrong ID: CRC covers the ID */
    tms_sensors_t s;
    CHECK(dec_tms_sensors(&g, &s, &c) == CAN_ERR_CRC);
    CHECK(dec_bms_thermal(&g, &out, &c) == CAN_ERR_ID);
    /* VCU request with an out-of-range enum */
    vcu_req_t r = {.setpoint = 25.0f, .mode_req = 1u, .ctrl_sel = 0u};
    enc_vcu_req(&r, 0u, &f);
    f.data[1] = 7u;
    f.data[7] = tms_crc8(f.id, f.data, 7);
    vcu_req_t r2;
    CHECK(dec_vcu_req(&f, &r2, &c) == CAN_ERR_RANGE);
}

void test_rx_monitor(void);
void test_rx_monitor(void)
{
    rx_monitor_t m;
    rxm_init(&m, 300u);
    CHECK(rxm_state(&m, 0u) == RXM_NEVER);
    CHECK(rxm_on_frame(&m, CAN_OK, 0u, 0u));
    CHECK(rxm_on_frame(&m, CAN_OK, 1u, 100u));
    CHECK(rxm_state(&m, 350u) == RXM_VALID);
    CHECK(rxm_state(&m, 401u) == RXM_TIMEOUT);
    CHECK(m.n_timeout == 1u);
    /* one lost frame (delta 2) is tolerated */
    CHECK(rxm_on_frame(&m, CAN_OK, 3u, 500u));
    CHECK(rxm_state(&m, 500u) == RXM_VALID);
    /* repeated counter is rejected but not yet an error */
    CHECK(!rxm_on_frame(&m, CAN_OK, 3u, 600u));
    CHECK(rxm_state(&m, 600u) == RXM_VALID);
    /* counter wraps 15 -> 0 */
    rxm_init(&m, 300u);
    CHECK(rxm_on_frame(&m, CAN_OK, 15u, 0u));
    CHECK(rxm_on_frame(&m, CAN_OK, 0u, 100u));
    /* three bad frames in a row latch an E2E error */
    CHECK(!rxm_on_frame(&m, CAN_ERR_CRC, 0u, 200u));
    CHECK(!rxm_on_frame(&m, CAN_ERR_CRC, 0u, 300u));
    CHECK(rxm_state(&m, 300u) == RXM_VALID);
    CHECK(!rxm_on_frame(&m, CAN_ERR_CRC, 0u, 400u));
    CHECK(rxm_state(&m, 400u) == RXM_E2E_ERROR);
    /* good frames are not used until 5 in a row have arrived */
    uint8_t ctr = 1u;
    for (int i = 0; i < 4; i++) {
        CHECK(!rxm_on_frame(&m, CAN_OK, ctr++, 500u + 100u * (uint32_t)i));
    }
    CHECK(rxm_on_frame(&m, CAN_OK, ctr++, 900u));
    CHECK(rxm_state(&m, 900u) == RXM_VALID);
    /* a jump of 3 or more counts as an error */
    CHECK(!rxm_on_frame(&m, CAN_OK, (uint8_t)(ctr + 4u), 1000u));
}
