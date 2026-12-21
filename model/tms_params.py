"""Single source of truth for the plant and controller parameters.

`python3 model/design.py` reads this file and generates:
  - src/plant/plant_params_gen.h   (C plant, SIL)
  - src/ctrl/tms_gains_gen.h       (controller gains, LQG/MPC matrices)
  - simulink/tms_params.m          (Simulink model workspace)

Units are SI unless the name says otherwise: temperatures in degC, power in W,
mass flow in kg/s, heat capacity in J/K, conductance in W/K, time in s.
The numbers describe a generic mid-size EV (75 kWh, 400 V pack, ~150 kW
drive). They are plausible engineering values chosen for a bench study, not
data from a real vehicle.
"""

PLANT = {
    # --- HV battery --------------------------------------------------------
    "C_BATT": 3.0e5,          # effective pack heat capacity (300 kg x 1000 J/kgK)
    "R25_PACK": 0.060,        # pack internal resistance at 25 degC (ohm)
    "R_TEMP_COEF": 0.025,     # R(T) = R25 * exp(k * (25 - T)), clamped
    "R_MAX_FACTOR": 4.0,      # cap on R(T)/R25 at very low temperature
    "V_NOM": 400.0,           # nominal pack voltage (V)
    "CAP_KWH": 75.0,          # usable capacity (kWh)
    "UA_PACK_AMB": 15.0,      # pack <-> ambient leakage (W/K)
    # cold plate: 1/UA = 1/UA_WALL + 1/(H0 * (mdot/MDOT_REF)^0.8)
    "UA_B_WALL": 800.0,
    "H0_B": 800.0,
    "MDOT_REF": 0.20,
    "C_COOL_B": 2.8e4,        # battery-loop coolant + cold plate (8 kg glycol)
    "UA_COOL_B_AMB": 10.0,
    "CP_COOLANT": 3500.0,     # 50/50 water-glycol (J/kgK)
    # --- chiller (cools) / PTC heater (heats): one bidirectional MV ---------
    "Q_CHILL_MAX_25": 7000.0, # chiller capacity at 25 degC ambient (W)
    "Q_CHILL_AMB_COEF": 0.010,# capacity falls 1 %/K above 25 degC ambient
    "T_EVAP": 2.0,            # refrigerant evaporating temperature (degC)
    "EPS_CHILLER": 0.8,       # chiller effectiveness on the coolant side
    "Q_HEAT_MAX": 5000.0,     # PTC heater capacity (W)
    "TAU_THERMAL_ACT": 6.0,   # compressor / heater first-order lag (s)
    "COP_20": 3.5,            # chiller COP at 20 degC ambient
    "COP_AMB_COEF": 0.04,     # COP falls 0.04 per K of ambient
    "COP_MIN": 1.2,
    "ETA_HEATER": 0.95,
    # --- pumps ---------------------------------------------------------------
    "MDOT_B_MIN": 0.03, "MDOT_B_MAX": 0.30,
    "MDOT_M_MIN": 0.03, "MDOT_M_MAX": 0.30,
    "TAU_PUMP": 1.0,
    "K_PUMP_POWER": 4000.0,   # P_pump = K * mdot^3 (W) -> 108 W at 0.3 kg/s
    # --- e-motor + inverter --------------------------------------------------
    "C_MOTOR": 2.5e4,
    "ETA_DRIVE": 0.92,
    "P_LOSS_IDLE": 300.0,
    "UA_M_WALL": 300.0,
    "H0_M": 400.0,
    "C_COOL_M": 1.75e4,
    "UA_RAD_0": 100.0,        # radiator conductance, fan off, vehicle stopped
    "UA_RAD_FAN": 700.0,      # added at 100 % fan
    "UA_RAD_SPEED": 15.0,     # added per m/s of vehicle speed (ram air)
    # --- vehicle (for drive cycles) ------------------------------------------
    "MASS": 2000.0, "CRR": 0.010, "CDA": 0.65, "RHO_AIR": 1.2, "G": 9.81,
    "P_AUX": 400.0,           # 12 V loads (W)
    "REGEN_LIMIT": 60000.0,   # max regen power at the wheels (W)
}

SENSORS = {
    "NOISE_T_CELL": 0.05,     # 1-sigma (K)
    "NOISE_T_COOL": 0.05,
    "NOISE_T_MOTOR": 0.20,
    "QUANT_T": 0.1,           # CAN resolution for temperatures (K)
    "T_CELL_HOTSPOT": 1.5,    # max-cell sensor reads above the lumped mean (K)
}

CONTROL = {
    "TS": 1.0,                # control task period (s)
    "U_MIN": -5000.0,         # thermal MV: negative = heat, positive = cool (W)
    "U_MAX": 7000.0,
    "DU_MAX": 1500.0,         # MV rate limit per control period (W)
    "MDOT_LIN": 0.15,         # operating point for the linear models
    # gain-scheduled PID breakpoints (battery pump mass flow, kg/s)
    "GS_MDOT": [0.05, 0.10, 0.15, 0.22, 0.30],
    # LQR / MPC weights (deviation variables)
    "Q_TB": 1.0,              # (K)^-2
    "R_U": 2.0e-7,            # (W)^-2
    "R_DU": 2.0e-7,           # (W)^-2, MPC only
    "MPC_N": 40,              # horizon (steps of MPC_TS)
    "MPC_TS": 3.0,            # MPC model sample time (s), runs every 3rd tick
    "MPC_ITERS": 60,          # fixed FISTA iterations -> bounded run time
    # Kalman filter noise (process noise on the disturbance is what sets
    # how fast the heat-load estimate moves)
    "KF_Q_T": 1e-4, "KF_Q_ACT": 100.0, "KF_Q_D": 4.0e4,
    "KF_R_TB": 0.05**2 + 0.1**2 / 12, "KF_R_TC": 0.05**2 + 0.1**2 / 12,
    # motor loop (common to all variants)
    "T_COOL_M_TARGET": 55.0,
    "KP_FAN": 0.08, "KI_FAN": 0.004,
}

DERATE = {
    # battery discharge power limit vs max cell temperature (degC, kW)
    "BATT_DIS_T": [-20.0, -10.0, 0.0, 10.0, 45.0, 50.0, 55.0, 60.0],
    "BATT_DIS_KW": [30.0, 60.0, 110.0, 160.0, 160.0, 120.0, 50.0, 0.0],
    # battery charge power limit vs max cell temperature (degC, kW)
    "BATT_CHG_T": [-10.0, 0.0, 10.0, 15.0, 40.0, 45.0, 50.0, 55.0],
    "BATT_CHG_KW": [0.0, 10.0, 50.0, 150.0, 150.0, 80.0, 20.0, 0.0],
    # e-motor torque fraction vs winding temperature
    "MOTOR_T": [140.0, 150.0, 160.0, 170.0],
    "MOTOR_FRAC": [1.0, 0.8, 0.4, 0.0],
    "SLEW_KW_PER_S": 20.0,    # max decrease/increase rate of the limit
}
