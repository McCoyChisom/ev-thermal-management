# Functional specification: EV thermal-management controller (TMS)

Version 0.1, December 2026. Personal bench / portfolio project. The functions
below are implemented in `src/app/tms_app.c` and `src/ctrl/controller.c` and
verified in software-in-the-loop only (see the Verification column). Nothing
has run on a vehicle or on vehicle hardware.

## 1. Item

The TMS controls the temperature of the HV battery and of the e-motor and
inverter, and tells the rest of the vehicle how much power the battery and
motor may deliver at their present temperatures.

**Inside the item:** temperature control of the battery coolant loop (chiller,
PTC heater, pump), motor coolant loop (pump, radiator fan), HV power derating,
input supervision and fault reactions, CAN communication.

**Outside the item (assumed):** the BMS (cell temperatures, current, SOC, its
own cell-voltage protection and contactor control), the VCU (driver demand,
applies the limits), the motor controller (applies the torque fraction), the
actuators and their drivers. The BMS remains responsible for opening the
contactors; the TMS only requests it.

## 2. Operating modes

| Mode | Entered when | Behaviour |
|---|---|---|
| INIT | power-up | No actuation. Power limits 0. Waits for BMS_Thermal and TMS_Sensors |
| NORMAL | first valid BMS and sensor frames, no fault | Closed-loop control, table derating |
| DEGRADED | any fault in the DEGRADED set (section 5) | Limp limits (≤ 40 kW discharge, 0 kW charge and regen), pumps full, fallback control (6.3) |
| SAFE | battery over-temperature (hottest cell > 58 °C) | Limits 0 kW immediately, HV-off request, maximum cooling |

Transitions only go towards INIT → NORMAL → DEGRADED → SAFE within a drive
cycle; DEGRADED and SAFE are left only by a new ignition cycle (restart).

## 3. Functional requirements

| ID | Requirement | Verification |
|---|---|---|
| TMS-F-01 | Hold the hottest-cell temperature at the setpoint received in VCU_ThermalReq (clamped 5..40 °C) using the chiller (cooling) and PTC heater (heating) | SIL ranking runs; `test_all_controllers_cool_when_hot_and_respect_limits` |
| TMS-F-02 | Without a valid VCU request, use 30 °C (drive) or 25 °C (charge, last requested mode) | `test_app_vcu_loss_uses_default_setpoint` |
| TMS-F-03 | Never command more cooling than the chiller can deliver: limit = min(rating at ambient, 0.8 mdot c_p (T_coolant - 2 °C)); never command cooling to a chiller that reports a fault | `test_chiller_capacity_estimate`, `test_app_pump_and_chiller_faults` |
| TMS-F-04 | Limit the change of the thermal command to 1500 W per second | code review; SIL |
| TMS-F-05 | Provide four selectable control laws (PID, gain-scheduled PID, LQG, MPC) behind one interface, each with bounded execution time and anti-windup | `test_pid_anti_windup`, `test_mpc_solver_box_and_optimality`, SIL |
| TMS-F-06 | Schedule battery pump flow from the thermal command, temperature error and pack current; full flow in DEGRADED and SAFE | SIL, `test_app_bms_timeout...` |
| TMS-F-07 | Hold motor-loop coolant at 55 °C with the radiator fan (PI, conditional integration); schedule motor pump flow from motor temperature | SIL |
| TMS-F-10 | Publish battery discharge and charge power limits from the temperature tables in section 4, every 100 ms | `test_derate_tables`, `fast_charge_hot` run |
| TMS-F-11 | Limits fall at no more than 100 kW/s and rise at no more than 20 kW/s, except entry to SAFE (immediate 0) | `test_slew`, `test_app_derate_slew_rates`, `test_app_overtemp_goes_safe` |
| TMS-F-12 | Publish a motor torque fraction from motor temperature (section 4); 50 % if motor temperature is unavailable | `test_app_motor_derate` |
| TMS-F-13 | Publish power limits of 0 until the first valid cell temperature has been received | `test_app_no_power_before_data` |
| TMS-F-20 | Detect and react to the faults in section 5 within the stated times | `test_app_*`, SIL `fault_*` runs |
| TMS-F-30 | Send TMS_Command and TMS_Limits every 100 ms and TMS_Status every 1 s, each with alive counter and CRC | RT SIL check, `test_all_messages_roundtrip` |

## 4. Derating tables (linear interpolation, clamped at the ends)

Battery discharge (hottest cell °C → kW): -20 → 30, -10 → 60, 0 → 110,
10 → 160, 45 → 160, 50 → 120, 55 → 50, 60 → 0.

Battery charge, including regen (°C → kW): -10 → 0, 0 → 10, 10 → 50,
15 → 150, 40 → 150, 45 → 80, 50 → 20, 55 → 0.

Motor torque fraction (winding °C → fraction): 140 → 1.0, 150 → 0.8,
160 → 0.4, 170 → 0.

These are illustrative numbers in the shape real packs use (no charging near
or below freezing because of lithium plating; reduction above 40 to 45 °C).
They are not from any cell datasheet.

## 5. Faults and reactions

Every fault must be present in 3 consecutive 100 ms samples before it is
latched (debounce); it stays latched for the drive cycle.

| Bit | Fault | Detection | Reaction |
|---|---|---|---|
| 0x0001 | Cell temperature out of range | < -40 or > 100 °C, or BMS sensor-fault flag | DEGRADED, cell feedback not used |
| 0x0002 | Cell temperature rate | change > 2 K in 100 ms | DEGRADED, cell feedback not used |
| 0x0004 | Cell temperature stuck | identical value for 30 s (relies on normal sensor noise; see HARA assumptions) | DEGRADED, cell feedback not used |
| 0x0008 | Coolant temperature out of range | battery loop outside -40..110, motor loop outside -40..130 °C | DEGRADED |
| 0x0010 | Motor temperature out of range | outside -40..220 °C | DEGRADED, motor 50 % |
| 0x0020 | BMS_Thermal timeout | no accepted frame for 300 ms | DEGRADED, cell feedback not used |
| 0x0040 | BMS_Thermal E2E | 3 rejected frames in a row (CRC/DLC/counter) | DEGRADED, cell feedback not used |
| 0x0080 | TMS_Sensors comm | timeout or E2E | DEGRADED, open-loop fallback |
| 0x0100 | MCU_Thermal comm | timeout or E2E | DEGRADED, motor 50 %, fan full |
| 0x0200 | Battery pump fault | flag from the pump driver | DEGRADED |
| 0x0400 | Motor pump fault | flag from the pump driver | DEGRADED |
| 0x0800 | Chiller fault | flag from the chiller | DEGRADED, no cooling commanded |
| 0x1000 | Battery over-temperature | valid hottest cell > 58 °C | **SAFE** |
| 0x2000 | Motor over-temperature | > 175 °C | motor fraction 0 via the table |
| 0x4000 | VCU request comm | timeout (3 s) or E2E | default setpoint, mode unchanged |
| 0x8000 | Cell/coolant implausible | \|T_cell - T_coolant\| > 25 K for 10 s | DEGRADED, cell feedback not used |

## 6. Control

### 6.1 Normal
The selected controller (docs/controller-design.md) computes the thermal
command every 1 s from the hottest-cell and battery-coolant temperatures.

### 6.2 Limits given to every controller
Lower bound -5000 W (heater), upper bound min(7000 W, chiller capacity
estimate), 0 if the chiller is faulted; then the 1500 W/s rate limit.

### 6.3 Fallback without cell temperature
If the coolant sensor still works: cooling only,
`Q = 800 W/K x (T_coolant - (setpoint - 6 K))`, between 0 and 5000 W. If not:
5000 W of cooling if the last valid cell temperature was above setpoint - 2 K,
otherwise off. Heating without a cell temperature is never allowed.

## 7. Timing

| Task | Period | Priority | Work |
|---|---|---|---|
| comm | 10 ms | highest | drain CAN receive (≤ 64 frames per period) |
| fast | 100 ms | high | supervision, faults, modes, derating, send command and limits |
| ctrl | 1000 ms | medium | control law, scheduling, send status |

One mutex (priority inheritance) protects the application state.

## 8. Assumptions and open points

- The cell-temperature sensor shows noise of at least one LSB (0.1 K); a
  perfectly quiet but healthy sensor would trip the stuck detection. A real
  design would use a model-based check (e.g. the Kalman innovation) instead.
- The pump fault relies on the pump driver's diagnostic flag. Detection from
  temperatures alone (no flow → coolant and cell diverge) is not implemented.
- CAN bit rate and physical layer are not chosen yet: only virtual buses used.
- Limits are published, not enforced: the VCU, BMS and MCU must apply them.
