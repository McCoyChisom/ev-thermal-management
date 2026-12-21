# Plant model: battery and e-motor coolant loops

The plant is written three times with the same equations:

| Where | File | Used for | Run? |
|---|---|---|---|
| C, double precision | `src/plant/plant.c` | SIL (`sil_run`, `plant-node`, tests) | Yes, every SIL result |
| Python | `model/plant.py` | Reference, controller design, equivalence test | Yes |
| Simulink | `simulink/build_tms_plant.m` builds `tms_plant.slx` | Model-based design view | **Not run** (no MATLAB here) |

`tests/check_plant_equivalence.py` runs the C and Python plants open loop on the
same 900 s input profile and fails if they differ. Last result: largest
temperature difference 5e-8 K (both use RK4 at 0.1 s).

All parameters live in `model/tms_params.py`. They are plausible values for a
generic mid-size EV (75 kWh, 400 V, about 150 kW), chosen for a bench study.
They are not data from any real vehicle.

## Layout

```
        battery loop                                   motor loop
  +-------------------+                         +---------------------+
  | HV pack  (T_b)    |  Joule heat I^2 R(T)    | motor + inverter    |  losses (1-eta)|P|
  |  C = 300 kJ/K     |                         |  (T_m)  C = 25 kJ/K |
  +---------+---------+                         +----------+----------+
            | UA_b(mdot_b)  cold plate                     | UA_m(mdot_m) jacket
  +---------+---------+                         +----------+----------+
  | coolant (T_cb)    |--> chiller (+Q) / PTC   | coolant (T_cm)      |--> radiator + fan
  |  C = 28 kJ/K      |    heater (-Q)          |  C = 17.5 kJ/K      |    UA_rad(fan, v)
  +---------+---------+                         +----------+----------+
            ^ pump mdot_b (0.03..0.30 kg/s)                ^ pump mdot_m
```

## States

| # | State | Unit |
|---|---|---|
| 0 | `T_b` battery (lumped cells) | °C |
| 1 | `T_cb` battery-loop coolant and cold plate | °C |
| 2 | `Q_act` actual chiller (+) / heater (-) power | W |
| 3 | `mdot_b` battery pump flow | kg/s |
| 4 | `T_m` motor and inverter | °C |
| 5 | `T_cm` motor-loop coolant | °C |
| 6 | `mdot_m` motor pump flow | kg/s |
| 7 | `SOC` | 0..1 |

## Equations

Pack resistance falls as the pack warms (capped at 4x at very low temperature):
`R(T_b) = R25 * min(exp(0.025 (25 - T_b)), 4)`, `R25 = 60 mΩ`.
Joule heat: `Q_gen = (P_batt / V)^2 R(T_b)`.

Cold-plate and jacket conductance depend on flow (wall resistance in series
with a flow-dependent film, film coefficient ∝ mdot^0.8):
`1/UA = 1/UA_wall + 1/(H0 (mdot / 0.2)^0.8)`.
For the battery this gives 198 W/K at 0.05 kg/s and 464 W/K at 0.30 kg/s.

Chiller capacity is the smaller of two limits, so the chiller can never pull
the coolant below the refrigerant's evaporating temperature:
`cap = max(0, min(7000 (1 - 0.01 max(T_amb - 25, 0)), 0.8 mdot_b c_p (T_cb - 2)))`.
The applied thermal power is `Q_app = clamp(Q_act, -5000, cap)`.

```
C_b  dT_b/dt  = Q_gen - UA_b (T_b - T_cb) - UA_pa (T_b - T_amb)
C_cb dT_cb/dt = UA_b (T_b - T_cb) - Q_app + UA_ca (T_amb - T_cb)
     dQ_act/dt = (clamp(Q_cmd, -5000, cap) - Q_act) / 6 s
     dmdot_b/dt = (clamp(mdot_b_cmd) - mdot_b) / 1 s        (0 if the pump has failed)
C_m  dT_m/dt  = P_loss - UA_m (T_m - T_cm)
C_cm dT_cm/dt = UA_m (T_m - T_cm) - Q_rad
     Q_rad    = mdot_m c_p (1 - exp(-UA_rad / (mdot_m c_p))) (T_cm - T_amb)
     UA_rad   = 100 + 700 fan + 15 v
     dSOC/dt  = -P_batt / (75 kWh)
```

Electrical power drawn by the thermal system (counted in the energy metric and
fed back into the pack load): chiller `Q/COP` with `COP = max(1.2, 3.5 - 0.04 (T_amb - 20))`,
heater `Q/0.95`, pumps `4000 mdot^3` each, fan `400 W x duty`.

## Vehicle and cycles (`src/plant/scenario.c`, `plantnode.c`)

Wheel power from speed: `P = v (m a + m g C_rr + ½ ρ C_dA v²)`, regen capped at
60 kW. The battery delivers `P_wheel / 0.92 + 400 W + P_thermal`, clipped to
the ECU's discharge limit (and the motor's torque fraction); regen and charging
are clipped to the charge limit. Traction energy refused by a limit is counted.

The cycles are made up to stress the thermal system. They are **not** WLTP,
FTP or any regulatory cycle.

| Scenario | What it is |
|---|---|
| `urban_hot` | 220 s stop-and-go block repeated, 35 °C ambient, pack starts at 35 °C |
| `highway_hot` | 130 km/h with a 160 km/h burst every 300 s, 40 °C ambient |
| `track_hot` | 90 s laps: 12 s at 140 kW, 30 s at 35 kW, 8 s regen at 60 kW, 40 s at 25 kW |
| `sp_steps` | `track_hot` load at 25 °C ambient, setpoint 30 / 26 °C alternating every 600 s |
| `fast_charge_hot` | 150 kW DC charge from 10 % SOC (taper above 80 %), 38 °C ambient, pack at 40 °C |
| `cold_urban` | `urban_hot` at -10 °C with a cold-soaked pack, setpoint 15 °C (heater) |
| `fault_*` | `track_hot` with a fault injected at 600 s (pump, stuck sensor, out-of-range sensor, lost BMS frames, corrupted BMS frames) |

## Sensors (what the ECU sees)

- Max-cell temperature = lumped `T_b` + 1.5 K hot spot + noise (σ 0.05 K),
  then quantised to 0.1 K by the CAN signal.
- Coolant temperatures: noise σ 0.05 K, 0.1 K resolution. Motor: σ 0.2 K.
- The pump driver reports a failure 2 s after it happens.

## Known simplifications

- One lumped thermal mass per pack: no cell-to-cell spread beyond a fixed hot spot.
- No transport delay in the coolant lines; the actuator lag and the cold plate
  provide the dynamics the controllers see.
- No refrigerant cycle model: the chiller is a capacity limit plus a first-order lag.
- The two loops are not coupled (no valve between them, no shared radiator).
- Voltage is constant; SOC only matters for the charge taper.
