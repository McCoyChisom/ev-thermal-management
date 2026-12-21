# CAN interface

Machine-readable copy: [`dbc/tms.dbc`](../dbc/tms.dbc). Codec: `src/can/tms_can.c`.

## Bus

| Item | Value |
|---|---|
| Frame format | Classic CAN 2.0A, 11-bit IDs, DLC 8 |
| Bit rate | 500 kbit/s assumed. **Not configured anywhere yet**: only virtual buses (vcan, UDP) have been used |
| Byte order | Intel (little-endian) for every multi-byte signal |
| Protection | 4-bit alive counter in byte 6 bits 0..3, CRC-8 in byte 7 on every message |
| CRC | SAE J1850: polynomial 0x1D, init 0xFF, final XOR 0xFF (check value of "123456789" is 0x4B). Computed over the CAN ID's low byte, its high byte, then data bytes 0..6. Including the ID catches a frame that arrives under the wrong ID |

The counter + CRC scheme is modelled on AUTOSAR E2E profile 1. It is not a
certified E2E implementation.

## Messages

| ID | Name | Sender | Receiver | Cycle | Timeout at receiver |
|---|---|---|---|---|---|
| 0x110 | VCU_ThermalReq | VCU | TMS | 100 ms | 3000 ms (default setpoint, no mode change) |
| 0x120 | BMS_Thermal | BMS | TMS | 100 ms | 300 ms (DEGRADED) |
| 0x121 | TMS_Sensors | TMS I/O (coolant sensors, pump and chiller drivers) | TMS | 100 ms | 300 ms (DEGRADED) |
| 0x122 | MCU_Thermal | Motor controller | TMS | 100 ms | 300 ms (DEGRADED, motor 50 % limp) |
| 0x300 | TMS_Command | TMS | Pumps, chiller, heater, fan | 100 ms | 500 ms at actuators: chiller/heater off, pumps and fan full |
| 0x301 | TMS_Limits | TMS | BMS, VCU, MCU | 100 ms | (receivers' own policy) |
| 0x302 | TMS_Status | TMS | Diagnostics | 1000 ms | - |

In SIL, `plant-node` plays the VCU, BMS, MCU, TMS I/O and actuators.

## Signals

Raw value `r` maps to physical `phys = r x scale + offset`. Encoders round to
the nearest raw step and **saturate** at the field limits (never wrap); NaN
encodes as raw 0.

### 0x120 BMS_Thermal

| Bytes | Signal | Type | Scale | Offset | Unit | Range |
|---|---|---|---|---|---|---|
| 0-1 | T_cell_max | u16 | 0.1 | -40 | °C | -40 .. 6513.5 (valid -40 .. 100) |
| 2-3 | I_pack | s16 | 0.1 | 0 | A, + = discharge | ±3276.7 |
| 4 | SOC | u8 | 0.5 | 0 | % | 0 .. 127.5 |
| 5 | T_cell_min | u8 | 1 | -40 | °C | -40 .. 215 |
| 6 bit 4 | BMS_SensorFault | 1 bit | | | | |
| 6 bits 0-3 | AliveCounter | 4 bit | | | | 0..15 |
| 7 | CRC | u8 | | | | |

### 0x121 TMS_Sensors

| Bytes | Signal | Type | Scale | Offset | Unit |
|---|---|---|---|---|---|
| 0-1 | T_cool_batt | u16 | 0.1 | -40 | °C |
| 2-3 | T_cool_motor | u16 | 0.1 | -40 | °C |
| 4 | T_ambient | u8 | 0.5 | -40 | °C |
| 5 bit 0/1/2 | PumpBatt_Fault / PumpMotor_Fault / Chiller_Fault | bits | | | |

### 0x122 MCU_Thermal

| Bytes | Signal | Type | Scale | Offset | Unit |
|---|---|---|---|---|---|
| 0-1 | T_motor | u16 | 0.1 | -40 | °C |
| 2-3 | T_inverter | u16 | 0.1 | -40 | °C |
| 4-5 | VehicleSpeed | u16 | 0.1 | 0 | km/h |

### 0x110 VCU_ThermalReq

| Byte | Signal | Type | Scale | Offset | Unit / values |
|---|---|---|---|---|---|
| 0 | T_setpoint | u8 | 0.5 | -40 | °C (ECU clamps to 5..40) |
| 1 | ModeReq | u8 | | | 0 drive, 1 charge, 2 off; > 2 rejected as CAN_ERR_RANGE |
| 2 | CtrlSelect | u8 | | | 0 keep, 1 PID, 2 GS-PID, 3 LQG, 4 MPC (bench only, not acted on yet); > 4 rejected |

### 0x300 TMS_Command

| Bytes | Signal | Type | Scale | Unit |
|---|---|---|---|---|
| 0-1 | Q_cmd | s16 | 1 | W, + = chiller, - = heater |
| 2 | PumpBatt_Flow | u8 | 0.002 | kg/s |
| 3 | PumpMotor_Flow | u8 | 0.002 | kg/s |
| 4 | Fan_Duty | u8 | 0.5 | % |
| 5 bits 0-3 | TMS_Mode | 4 bit | | 0 OFF, 1 INIT, 2 NORMAL, 3 DEGRADED, 4 SAFE |

### 0x301 TMS_Limits

| Bytes | Signal | Type | Scale | Unit |
|---|---|---|---|---|
| 0-1 | P_dis_max | u16 | 0.1 | kW |
| 2-3 | P_chg_max | u16 | 0.1 | kW (also caps regen) |
| 4 | MotorTorqueFrac | u8 | 0.5 | % |
| 5 bits 0-3 | TMS_Mode | 4 bit | | |
| 5 bit 4 | HV_OffRequest | 1 bit | | |

### 0x302 TMS_Status

| Bytes | Signal | Type | Scale | Offset | Unit |
|---|---|---|---|---|---|
| 0 | T_target | u8 | 0.5 | -40 | °C |
| 1 | CtrlId | u8 | | | 1..4 |
| 2-3 | FaultWord | u16 | | | bits, see functional spec section 5 |
| 4-5 | CtrlExecTime | u16 | 1 | | µs (saturates at 65535) |

## Receive supervision (`rx_monitor_t`)

- **Timeout:** no accepted frame for 3 cycles (300 ms) → timeout. Before the
  first frame, a 2 s start-up grace applies.
- **Counter:** the counter must advance by 1 or 2 (one lost frame tolerated).
  A repeat (stuck sender) or a jump of 3+ rejects the frame and re-synchronises.
- **CRC / DLC / ID errors** reject the frame.
- **3 rejected frames in a row** latch an E2E error. The data is not used again
  until 5 good frames in a row have arrived. The fault bit in the ECU stays
  latched for the drive cycle either way.
- Range checks on decoded values belong to the application (fault monitor).

Tests: `test_crc8_check_value`, `test_all_messages_roundtrip`,
`test_saturation_and_nan`, `test_malformed_frames`, `test_rx_monitor`, and the
SIL runs `fault_can_loss` and `fault_can_crc`.
