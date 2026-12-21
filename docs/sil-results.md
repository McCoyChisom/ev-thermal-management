# SIL results (generated)

Generated 2026-12-09 by `python3 scripts/make_results.py` on Linux x86_64, Python 3.13.18. **Every number here is from a software-in-the-loop simulation:** the ECU's C code (the same code the RTOS builds run) controlling the C plant model through encoded CAN frames. No hardware, no vehicle, no physical CAN bus. Seed 12345, sensor noise on.

Metrics use the true hottest-cell temperature of the plant (lumped pack + 1.5 K hot spot), not the noisy sensor.

## Controller ranking scenarios

### urban_hot

| controller | RMS error, whole run (K) | RMS error after 600 s (K) | max cell (°C) | time > setpoint + 5 K (s) | thermal-system energy (kWh) | total MV movement (kW) |
|---|---|---|---|---|---|---|
| PID | 1.89 | 0.35 | 36.50 | 139 | 0.268 | 352 |
| Gain-scheduled PID | 1.89 | 0.47 | 36.50 | 138 | 0.267 | 333 |
| LQG | 1.78 | 0.08 | 36.50 | 137 | 0.290 | 636 |
| MPC | 1.78 | 0.08 | 36.50 | 138 | 0.290 | 206 |

### highway_hot

| controller | RMS error, whole run (K) | RMS error after 600 s (K) | max cell (°C) | time > setpoint + 5 K (s) | thermal-system energy (kWh) | total MV movement (kW) |
|---|---|---|---|---|---|---|
| PID | 3.25 | 0.83 | 39.50 | 354 | 0.528 | 330 |
| Gain-scheduled PID | 3.20 | 0.76 | 39.50 | 345 | 0.527 | 319 |
| LQG | 3.11 | 0.32 | 39.50 | 343 | 0.534 | 592 |
| MPC | 3.11 | 0.32 | 39.51 | 343 | 0.535 | 192 |

### track_hot

| controller | RMS error, whole run (K) | RMS error after 600 s (K) | max cell (°C) | time > setpoint + 5 K (s) | thermal-system energy (kWh) | total MV movement (kW) |
|---|---|---|---|---|---|---|
| PID | 1.16 | 0.17 | 33.79 | 0 | 0.431 | 245 |
| Gain-scheduled PID | 1.19 | 0.28 | 33.79 | 0 | 0.430 | 274 |
| LQG | 1.15 | 0.10 | 33.79 | 0 | 0.445 | 528 |
| MPC | 1.15 | 0.10 | 33.79 | 0 | 0.449 | 263 |

### sp_steps

| controller | RMS error, whole run (K) | RMS error after 600 s (K) | max cell (°C) | time > setpoint + 5 K (s) | thermal-system energy (kWh) | total MV movement (kW) |
|---|---|---|---|---|---|---|
| PID | 1.68 | 1.88 | 31.80 | 0 | 0.786 | 342 |
| Gain-scheduled PID | 1.59 | 1.79 | 31.80 | 0 | 0.668 | 412 |
| LQG | 1.76 | 1.98 | 31.80 | 0 | 0.821 | 694 |
| MPC | 1.76 | 1.98 | 31.80 | 0 | 0.819 | 360 |

### fast_charge_hot

| controller | RMS error, whole run (K) | RMS error after 600 s (K) | max cell (°C) | time > setpoint + 5 K (s) | thermal-system energy (kWh) | total MV movement (kW) | time to 80 % SOC (s) |
|---|---|---|---|---|---|---|---|
| PID | 13.34 | 12.28 | 41.92 | 2122 | 1.427 | 100 | 1332 |
| Gain-scheduled PID | 13.33 | 12.26 | 41.92 | 2107 | 1.438 | 94 | 1332 |
| LQG | 13.32 | 12.24 | 41.92 | 2103 | 1.468 | 72 | 1332 |
| MPC | 13.32 | 12.24 | 41.93 | 2104 | 1.468 | 28 | 1333 |

### cold_urban

| controller | RMS error, whole run (K) | RMS error after 600 s (K) | max cell (°C) | time > setpoint + 5 K (s) | thermal-system energy (kWh) | total MV movement (kW) |
|---|---|---|---|---|---|---|
| PID | 11.61 | 6.89 | 14.72 | 0 | 2.521 | 206 |
| Gain-scheduled PID | 11.65 | 6.98 | 14.36 | 0 | 2.539 | 482 |
| LQG | 11.57 | 6.81 | 15.01 | 0 | 2.549 | 275 |
| MPC | 11.57 | 6.81 | 15.02 | 0 | 2.548 | 96 |

![track_hot](img/track_hot.png)

![sp_steps](img/sp_steps.png)

![rms](img/rms_by_controller.png)

## Fault-injection runs (all four controllers)

| scenario | controller | faults latched | first fault (s) | DEGRADED from (s) | SAFE from (s) | final mode | max cell (°C) | traction energy refused (kWh) |
|---|---|---|---|---|---|---|---|---|
| fault_pump | PID | 0x0200 | 602.2 | 602.2 | - | DEGRADED | 33.79 | 4.488 |
| fault_pump | Gain-scheduled PID | 0x0200 | 602.2 | 602.2 | - | DEGRADED | 33.79 | 4.488 |
| fault_pump | LQG | 0x0200 | 602.2 | 602.2 | - | DEGRADED | 33.79 | 4.488 |
| fault_pump | MPC | 0x0200 | 602.2 | 602.2 | - | DEGRADED | 33.79 | 4.488 |
| fault_sensor_stuck | PID | 0x0004 | 630.0 | 630.0 | - | DEGRADED | 33.79 | 4.490 |
| fault_sensor_stuck | Gain-scheduled PID | 0x0004 | 629.9 | 629.9 | - | DEGRADED | 33.79 | 4.494 |
| fault_sensor_stuck | LQG | 0x0004 | 630.2 | 630.2 | - | DEGRADED | 33.79 | 4.484 |
| fault_sensor_stuck | MPC | 0x0004 | 630.2 | 630.2 | - | DEGRADED | 33.79 | 4.484 |
| fault_sensor_oor | PID | 0x8001 | 600.2 | 600.2 | - | DEGRADED | 33.79 | 4.507 |
| fault_sensor_oor | Gain-scheduled PID | 0x8001 | 600.2 | 600.2 | - | DEGRADED | 33.79 | 4.508 |
| fault_sensor_oor | LQG | 0x8001 | 600.2 | 600.2 | - | DEGRADED | 33.79 | 4.507 |
| fault_sensor_oor | MPC | 0x8001 | 600.2 | 600.2 | - | DEGRADED | 33.79 | 4.507 |
| fault_can_loss | PID | 0x0020 | 600.5 | 600.5 | - | DEGRADED | 33.79 | 4.507 |
| fault_can_loss | Gain-scheduled PID | 0x0020 | 600.5 | 600.5 | - | DEGRADED | 33.79 | 4.508 |
| fault_can_loss | LQG | 0x0020 | 600.5 | 600.5 | - | DEGRADED | 33.79 | 4.507 |
| fault_can_loss | MPC | 0x0020 | 600.5 | 600.5 | - | DEGRADED | 33.79 | 4.507 |
| fault_can_crc | PID | 0x0040 | 600.4 | 600.4 | - | DEGRADED | 33.79 | 4.507 |
| fault_can_crc | Gain-scheduled PID | 0x0040 | 600.4 | 600.4 | - | DEGRADED | 33.79 | 4.508 |
| fault_can_crc | LQG | 0x0040 | 600.4 | 600.4 | - | DEGRADED | 33.79 | 4.507 |
| fault_can_crc | MPC | 0x0040 | 600.4 | 600.4 | - | DEGRADED | 33.79 | 4.507 |

Faults are injected at 600 s. Fault bits: see `src/app/tms_app.h` and docs/functional-spec.md.

![fault_pump](img/fault_pump.png)

## Execution time of the 1 s control step on the build host

Wall-clock time of `tms_app_step_1s` (supervision of inputs, controller, scheduling), measured inside `sil_run` on the build host, a shared cloud VM. It shows relative cost only; target timing has to be measured on the target (Pi 4 under QNX: see README).

| controller | mean (µs) | max over all runs (µs) |
|---|---|---|
| PID | 0.06 | 16.8 |
| Gain-scheduled PID | 0.08 | 1.2 |
| LQG | 0.08 | 1.3 |
| MPC | 9.01 | 112.3 |

## Raw console output

```
urban_hot            pid    rms= 1.888 K  rms600= 0.355  Tmax= 36.50  Tmin= 30.00  over+5=  139 s  E_th= 0.268 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 1.1 us
urban_hot            gspid  rms= 1.891 K  rms600= 0.468  Tmax= 36.50  Tmin= 30.03  over+5=  138 s  E_th= 0.267 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 1.1 us
urban_hot            lqg    rms= 1.776 K  rms600= 0.081  Tmax= 36.50  Tmin= 29.99  over+5=  137 s  E_th= 0.290 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 1.3 us
urban_hot            mpc    rms= 1.778 K  rms600= 0.081  Tmax= 36.50  Tmin= 29.99  over+5=  138 s  E_th= 0.290 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 110.9 us
highway_hot          pid    rms= 3.252 K  rms600= 0.830  Tmax= 39.50  Tmin= 29.96  over+5=  354 s  E_th= 0.528 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 16.8 us
highway_hot          gspid  rms= 3.197 K  rms600= 0.757  Tmax= 39.50  Tmin= 29.99  over+5=  345 s  E_th= 0.527 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 0.7 us
highway_hot          lqg    rms= 3.111 K  rms600= 0.323  Tmax= 39.50  Tmin= 29.96  over+5=  343 s  E_th= 0.534 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 1.0 us
highway_hot          mpc    rms= 3.113 K  rms600= 0.320  Tmax= 39.51  Tmin= 29.96  over+5=  343 s  E_th= 0.535 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 73.8 us
track_hot            pid    rms= 1.158 K  rms600= 0.173  Tmax= 33.79  Tmin= 29.90  over+5=    0 s  E_th= 0.431 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 1.0 us
track_hot            gspid  rms= 1.190 K  rms600= 0.275  Tmax= 33.79  Tmin= 29.90  over+5=    0 s  E_th= 0.430 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 0.9 us
track_hot            lqg    rms= 1.145 K  rms600= 0.099  Tmax= 33.79  Tmin= 29.87  over+5=    0 s  E_th= 0.445 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 0.6 us
track_hot            mpc    rms= 1.147 K  rms600= 0.096  Tmax= 33.79  Tmin= 29.87  over+5=    0 s  E_th= 0.449 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 112.3 us
fast_charge_hot      pid    rms=13.343 K  rms600=12.279  Tmax= 41.92  Tmin= 27.28  over+5= 2122 s  E_th= 1.427 kWh  deficit= 0.000 kWh  soc80=  1332 s  derated= 1235 s  mode=2 faults=0x0000  exec max 1.3 us
fast_charge_hot      gspid  rms=13.328 K  rms600=12.257  Tmax= 41.92  Tmin= 26.85  over+5= 2107 s  E_th= 1.438 kWh  deficit= 0.000 kWh  soc80=  1332 s  derated= 1235 s  mode=2 faults=0x0000  exec max 0.7 us
fast_charge_hot      lqg    rms=13.318 K  rms600=12.242  Tmax= 41.92  Tmin= 26.11  over+5= 2103 s  E_th= 1.468 kWh  deficit= 0.000 kWh  soc80=  1332 s  derated= 1235 s  mode=2 faults=0x0000  exec max 0.7 us
fast_charge_hot      mpc    rms=13.320 K  rms600=12.243  Tmax= 41.93  Tmin= 26.09  over+5= 2104 s  E_th= 1.468 kWh  deficit= 0.000 kWh  soc80=  1333 s  derated= 1235 s  mode=2 faults=0x0000  exec max 79.5 us
sp_steps             pid    rms= 1.680 K  rms600= 1.879  Tmax= 31.80  Tmin= 26.27  over+5=    0 s  E_th= 0.786 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 0.9 us
sp_steps             gspid  rms= 1.593 K  rms600= 1.790  Tmax= 31.80  Tmin= 26.33  over+5=    0 s  E_th= 0.668 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 0.7 us
sp_steps             lqg    rms= 1.761 K  rms600= 1.976  Tmax= 31.80  Tmin= 26.13  over+5=    0 s  E_th= 0.821 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 0.9 us
sp_steps             mpc    rms= 1.762 K  rms600= 1.976  Tmax= 31.80  Tmin= 26.12  over+5=    0 s  E_th= 0.819 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 82.4 us
cold_urban           pid    rms=11.609 K  rms600= 6.894  Tmax= 14.72  Tmin= -8.50  over+5=    0 s  E_th= 2.521 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 0.7 us
cold_urban           gspid  rms=11.648 K  rms600= 6.982  Tmax= 14.36  Tmin= -8.50  over+5=    0 s  E_th= 2.539 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 1.2 us
cold_urban           lqg    rms=11.572 K  rms600= 6.812  Tmax= 15.01  Tmin= -8.50  over+5=    0 s  E_th= 2.549 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 0.8 us
cold_urban           mpc    rms=11.572 K  rms600= 6.811  Tmax= 15.02  Tmin= -8.50  over+5=    0 s  E_th= 2.548 kWh  deficit= 0.000 kWh  soc80=    -1 s  derated=    0 s  mode=2 faults=0x0000  exec max 103.3 us
fault_pump           pid    rms= 1.569 K  rms600= 1.308  Tmax= 33.79  Tmin= 30.34  over+5=    0 s  E_th= 0.221 kWh  deficit= 4.488 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x0200  exec max 5.0 us
fault_pump           gspid  rms= 1.716 K  rms600= 1.540  Tmax= 33.79  Tmin= 30.61  over+5=    0 s  E_th= 0.212 kWh  deficit= 4.488 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x0200  exec max 0.8 us
fault_pump           lqg    rms= 1.482 K  rms600= 1.156  Tmax= 33.79  Tmin= 30.19  over+5=    0 s  E_th= 0.229 kWh  deficit= 4.488 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x0200  exec max 1.2 us
fault_pump           mpc    rms= 1.476 K  rms600= 1.142  Tmax= 33.79  Tmin= 30.17  over+5=    0 s  E_th= 0.234 kWh  deficit= 4.488 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x0200  exec max 79.6 us
fault_sensor_stuck   pid    rms= 1.468 K  rms600= 1.118  Tmax= 33.79  Tmin= 28.22  over+5=    0 s  E_th= 0.382 kWh  deficit= 4.490 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x0004  exec max 1.1 us
fault_sensor_stuck   gspid  rms= 1.440 K  rms600= 1.031  Tmax= 33.79  Tmin= 28.29  over+5=    0 s  E_th= 0.378 kWh  deficit= 4.494 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x0004  exec max 0.4 us
fault_sensor_stuck   lqg    rms= 1.501 K  rms600= 1.193  Tmax= 33.79  Tmin= 28.17  over+5=    0 s  E_th= 0.385 kWh  deficit= 4.484 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x0004  exec max 0.4 us
fault_sensor_stuck   mpc    rms= 1.508 K  rms600= 1.204  Tmax= 33.79  Tmin= 28.16  over+5=    0 s  E_th= 0.385 kWh  deficit= 4.484 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x0004  exec max 76.5 us
fault_sensor_oor     pid    rms= 1.466 K  rms600= 1.114  Tmax= 33.79  Tmin= 28.22  over+5=    0 s  E_th= 0.382 kWh  deficit= 4.507 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x8001  exec max 0.3 us
fault_sensor_oor     gspid  rms= 1.436 K  rms600= 1.023  Tmax= 33.79  Tmin= 28.30  over+5=    0 s  E_th= 0.378 kWh  deficit= 4.508 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x8001  exec max 0.6 us
fault_sensor_oor     lqg    rms= 1.500 K  rms600= 1.191  Tmax= 33.79  Tmin= 28.17  over+5=    0 s  E_th= 0.385 kWh  deficit= 4.507 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x8001  exec max 0.4 us
fault_sensor_oor     mpc    rms= 1.507 K  rms600= 1.202  Tmax= 33.79  Tmin= 28.16  over+5=    0 s  E_th= 0.385 kWh  deficit= 4.507 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x8001  exec max 38.7 us
fault_can_loss       pid    rms= 1.465 K  rms600= 1.112  Tmax= 33.79  Tmin= 28.23  over+5=    0 s  E_th= 0.382 kWh  deficit= 4.507 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x0020  exec max 0.3 us
fault_can_loss       gspid  rms= 1.436 K  rms600= 1.021  Tmax= 33.79  Tmin= 28.30  over+5=    0 s  E_th= 0.378 kWh  deficit= 4.508 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x0020  exec max 0.3 us
fault_can_loss       lqg    rms= 1.499 K  rms600= 1.189  Tmax= 33.79  Tmin= 28.17  over+5=    0 s  E_th= 0.385 kWh  deficit= 4.507 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x0020  exec max 0.4 us
fault_can_loss       mpc    rms= 1.506 K  rms600= 1.200  Tmax= 33.79  Tmin= 28.16  over+5=    0 s  E_th= 0.385 kWh  deficit= 4.507 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x0020  exec max 39.4 us
fault_can_crc        pid    rms= 1.465 K  rms600= 1.112  Tmax= 33.79  Tmin= 28.23  over+5=    0 s  E_th= 0.382 kWh  deficit= 4.507 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x0040  exec max 0.4 us
fault_can_crc        gspid  rms= 1.436 K  rms600= 1.021  Tmax= 33.79  Tmin= 28.30  over+5=    0 s  E_th= 0.378 kWh  deficit= 4.508 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x0040  exec max 0.4 us
fault_can_crc        lqg    rms= 1.499 K  rms600= 1.189  Tmax= 33.79  Tmin= 28.17  over+5=    0 s  E_th= 0.385 kWh  deficit= 4.507 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x0040  exec max 1.0 us
fault_can_crc        mpc    rms= 1.506 K  rms600= 1.200  Tmax= 33.79  Tmin= 28.16  over+5=    0 s  E_th= 0.385 kWh  deficit= 4.507 kWh  soc80=    -1 s  derated=  156 s  mode=3 faults=0x0040  exec max 46.4 us
```
