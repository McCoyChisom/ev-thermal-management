# Hazard analysis and risk assessment (HARA)

**Status: a learning exercise in the ISO 26262-3 format, written for a
personal bench project.** The ratings are my own engineering estimates, made
without vehicle data, field data or review by a functional-safety assessor.
They must not be reused for a real vehicle. Nothing in this project has been
developed to an ASIL.

Item: the thermal-management controller defined in
[functional-spec.md](functional-spec.md) section 1.

## Method

Severity S0..S3, exposure E0..E4, controllability C0..C3 as in ISO 26262-3.
The ASIL follows the standard's table, which is the same as: S+E+C = 10 → D,
9 → C, 8 → B, 7 → A, otherwise QM (any class 0 → QM).

## Operational situations considered

| ID | Situation | Exposure basis |
|---|---|---|
| OS1 | Driving on a highway or overtaking, high power | E4: most drives |
| OS2 | Urban driving | E4 |
| OS3 | DC fast charging, vehicle parked, people nearby | E3: a few times a month for many drivers |
| OS4 | Parked after a hot drive, unattended, possibly in a garage | E4 |
| OS5 | Driving or charging at sub-zero temperature | E3 (regional) |

## Malfunctions (HAZOP-style guide words on the item's functions)

| Function | Guide word | Malfunction |
|---|---|---|
| Battery cooling | No / less | Insufficient cooling under high heat load |
| Battery cooling | More | Over-cooling (condensation, cold pack, reduced power) |
| Battery heating | More / unintended | Heater on while the pack is already hot |
| Derating | Too late / too little | Limits stay high while the pack overheats |
| Derating | Too early / too much / sudden | Unexpected large loss of propulsion power |
| Charge limit | Too high at low temperature | Charging or regen a cold pack |
| Motor derating | Too little | Motor overheats |
| Fault detection | Missed | Wrong temperature used for all of the above |

## Hazardous events and ratings

| ID | Hazardous event | Sit. | S | E | C | ASIL | Rationale |
|---|---|---|---|---|---|---|---|
| HE1 | Pack overheats into thermal runaway while driving (insufficient cooling and limits not reduced) | OS1 | S3 | E4 | C2 | C | Fire with occupants inside; warning time usually lets most drivers stop and leave (C2) |
| HE2 | Pack overheats into thermal runaway during fast charge | OS3 | S3 | E3 | C2 | B | Fire near people; charging can be stopped |
| HE3 | Thermal runaway after parking (heater stuck on, or hot pack with no cooling) | OS4 | S3 | E4 | C3 | **D** | Nobody present to react |
| HE4 | Sudden large loss of propulsion power on a highway (spurious derating, e.g. a false over-temperature) | OS1 | S2 | E4 | C2 | B | Rear-end risk; most drivers can pull over (C2) |
| HE5 | Loss of power while overtaking | OS1 | S3 | E2 | C2 | A | Overtaking at the moment of a fault is rare (E2) |
| HE6 | Charging / strong regen into a pack below 0 °C (lithium plating → later internal short) | OS5 | S3 | E3 | C3 | **C** | Latent; the driver cannot notice or react |
| HE7 | Over-cooling, reduced power, condensation | OS2 | S1 | E4 | C1 | QM | Inconvenience only |
| HE8 | Motor overheats, torque lost | OS1 | S2 | E4 | C1 | A | Gradual, motor controller also protects |

HE3 relies on the TMS acting while the vehicle is parked, which this
prototype does not do: the TMS runs only while the ECU is awake.

## Safety goals

| ID | Safety goal | ASIL | From | Safe state |
|---|---|---|---|---|
| SG1 | Prevent the battery from exceeding its maximum permitted temperature in any operating state, including parked | D | HE1, HE2, HE3 | Power limits 0, HV off requested, maximum cooling |
| SG2 | Prevent charging or regenerative braking of the pack below its minimum permitted temperature | C | HE6 | Charge limit 0 |
| SG3 | Prevent an unintended, sudden reduction of propulsion power | B | HE4, HE5 | Power reduced at a controlled rate, with driver warning |
| SG4 | Prevent motor damage from over-temperature without warning | A | HE8 | Torque fraction reduced |

SG1 and SG3 pull in opposite directions (reduce power vs. don't reduce it
suddenly). The design resolves this with a rate limit on decreases (100 kW/s)
except on entry to SAFE.

## Functional safety requirements and how this prototype addresses them

| FSR | Requirement | Goal | Implemented as | Verified (SIL only) |
|---|---|---|---|---|
| FSR1 | Detect loss, corruption, staleness and implausibility of the cell temperature within 500 ms (timeout, E2E, range, rate); stuck within 30 s; implausible within 10 s | SG1, SG2 | rx monitor + fault monitor | `test_rx_monitor`, `test_app_*`, `fault_can_*`, `fault_sensor_*` |
| FSR2 | On loss of cell temperature, reduce discharge to ≤ 40 kW and charge/regen to 0 kW and keep cooling (temperature unknown, so it may be too cold to charge) | SG1, SG2 | DEGRADED limp limits, coolant-based fallback | `test_app_bms_timeout...`, `fault_*` runs |
| FSR3 | Hottest cell > 58 °C: request HV off and set limits to 0 immediately | SG1 | SAFE mode | `test_app_overtemp_goes_safe` |
| FSR4 | Reduce discharge and charge limits with temperature (tables) | SG1, SG2 | derating | `test_derate_tables` |
| FSR5 | Charge limit 0 at or below -10 °C | SG2 | table | `test_derate_tables` |
| FSR6 | Limit decreases at no more than 100 kW/s (except SAFE) | SG3 | slew | `test_app_derate_slew_rates` |
| FSR7 | A false over-temperature must not cause SAFE: implausible values are never treated as hot | SG3 | range check before over-temperature check | `test_app_out_of_range_sensor` |
| FSR8 | Actuators fall back to chiller off, pumps and fan full when commands stop for 500 ms | SG1 | actuator side (plant-node in SIL) | RT SIL check |
| FSR9 | Publish limits 0 until valid temperatures exist | SG1, SG2 | INIT limits | `test_app_no_power_before_data` |

## Gaps (what a real ASIL C/D development would need, not done here)

- A second, independent over-temperature path (e.g. in the BMS) so that SG1
  does not depend on one ECU and one sensor chain (ASIL decomposition).
- Parked monitoring (HE3) with a wake-up source.
- Hardware metrics (SPFM/LFM), a safety-qualified MCU and RTOS, MISRA C
  compliance evidence, memory protection between tasks, a watchdog, startup
  and periodic self-tests.
- Real E2E library with data IDs per message, and a FTTI analysis based on
  measured thermal time constants of a real pack.
- Driver warning on derating (SG3) is assumed to be handled by the VCU.
