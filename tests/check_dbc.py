"""Decode frames made by the C codec with dbc/tms.dbc (cantools) and compare
with the values the C side encoded. Catches any drift between the DBC and the
code (start bits, scale, offset, signedness).  Usage: check_dbc.py <can_vectors>"""
import os
import subprocess
import sys

import cantools

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
EXPECT = {
    "VCU_ThermalReq": {"T_setpoint": 27.5, "ModeReq": 1, "CtrlSelect": 3, "AliveCounter": 5},
    "BMS_Thermal": {"T_cell_max": 31.3, "I_pack": -123.4, "SOC": 55.5, "T_cell_min": 27.0,
                    "BMS_SensorFault": 1, "AliveCounter": 6},
    "TMS_Sensors": {"T_cool_batt": 18.3, "T_cool_motor": 61.7, "T_ambient": -12.5, "PumpBatt_Fault": 1,
                    "PumpMotor_Fault": 0, "Chiller_Fault": 1, "AliveCounter": 7},
    "MCU_Thermal": {"T_motor": 151.2, "T_inverter": 88.8, "VehicleSpeed": 131.4, "AliveCounter": 8},
    "TMS_Command": {"Q_cmd": -4321, "PumpBatt_Flow": 0.15, "PumpMotor_Flow": 0.3, "Fan_Duty": 55.5,
                    "TMS_Mode": 3, "AliveCounter": 9},
    "TMS_Limits": {"P_dis_max": 123.4, "P_chg_max": 20.0, "MotorTorqueFrac": 40.0, "TMS_Mode": 4,
                   "HV_OffRequest": 1, "AliveCounter": 10},
    "TMS_Status": {"T_target": 25.0, "CtrlId": 4, "FaultWord": 0x8421, "CtrlExecTime": 1234, "AliveCounter": 11},
}


def main():
    db = cantools.database.load_file(os.path.join(ROOT, "dbc", "tms.dbc"), strict=False)
    lines = subprocess.run([sys.argv[1]], check=True, capture_output=True, text=True).stdout.split("\n")
    bad = 0
    seen = 0
    for line in filter(None, lines):
        parts = line.split()
        name, fid, data = parts[0], int(parts[1], 16), bytes(int(b, 16) for b in parts[2:])
        msg = db.get_message_by_frame_id(fid)
        if msg.name != name:
            print(f"FAIL id 0x{fid:03X}: DBC name {msg.name}, code name {name}")
            bad += 1
            continue
        dec = msg.decode(data, decode_choices=False, scaling=True)
        for sig, val in EXPECT[name].items():
            seen += 1
            if abs(float(dec[sig]) - float(val)) > 1e-6 + 1e-3 * abs(float(val)):
                print(f"FAIL {name}.{sig}: DBC decodes {dec[sig]}, C encoded {val}")
                bad += 1
    print(f"{seen} signals checked, {bad} mismatches")
    return 1 if bad or seen == 0 else 0


if __name__ == "__main__":
    sys.exit(main())
