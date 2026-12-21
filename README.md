# ev-thermal-management

Battery and e-motor thermal management for an electric vehicle: a plant
model of the two coolant loops, an ECU in Embedded C that controls them over
CAN, four control laws compared on the same cycles (PID, gain-scheduled PID,
LQG, MPC), HV battery derating, fault handling, a functional specification
and a HARA. The ECU runs as tasks on POSIX (Linux, and QNX by design) and on
the FreeRTOS kernel.

This is a personal bench and portfolio project, built in December 2026, the
second after the [Pi 4 instrument cluster](../pi4-instrument-cluster/). It is
entirely software-in-the-loop so far: **no vehicle, no ECU hardware, no
physical CAN bus and no real battery are involved, and every result below is
from simulation.**

## Status (2026-12-09)

| Part | State | How it was checked |
|---|---|---|
| Plant model in C and Python | Done | Python and C agree to 5e-8 K on a 900 s open-loop profile (test) |
| Plant model in Simulink | Script written | **Simulink not run** (no MATLAB here). The block's equations were run in GNU Octave and match the Python model exactly at 200 random points (test) |
| PID, gain-scheduled PID, LQG, MPC in C | Done | 34 unit and SIL test cases; 44 SIL runs |
| HV derating, fault monitor, modes | Done | Unit tests and 5 fault-injection scenarios x 4 controllers |
| CAN messages, DBC | Done | Codec round-trip tests; the DBC decodes C-encoded frames to the same 38 values (cantools) |
| ECU on POSIX threads (`tms-ecu`) | Run on Linux | Two processes over a simulated UDP CAN bus: 5/5 checks PASS |
| ECU on FreeRTOS (`tms-ecu-freertos`) | Run on the FreeRTOS POSIX simulator | Same setup, ran 25 s, no overruns |
| ECU on QNX 8.0 / Pi 4 | **Not built yet** | Needs the QNX SDP on the laptop: steps in [docs/rtos.md](docs/rtos.md) |
| SocketCAN `vcan0` | Code path written | **Not run**: the cloud VM has no vcan module. CI job and Pi steps provided |
| Functional spec, HARA | Written | A learning exercise, not reviewed by a safety assessor |
| CI workflow | Written | **Has not run**: the repository is not on GitHub yet |
| Builds | gcc and clang with `-Werror`, ASan + UBSan clean, clang-tidy and cppcheck clean | |

### What is real and what is simulated

| Part | Used here | Real or simulated |
|---|---|---|
| Battery, coolant loops, chiller, heater, pumps, radiator, motor | C plant model (`src/plant`) | Simulated |
| Drive and charge cycles | Synthetic profiles, not WLTP or FTP | Simulated |
| BMS, VCU, motor controller, sensors | `plant-node` sends their CAN frames | Simulated |
| CAN bus | In-memory frames (`sil_run`) or UDP on loopback (`tms-ecu` + `plant-node`) | Simulated; real CAN frames, codec, counters and CRCs |
| ECU code | The same C code in every build | Real code, running on a Linux VM |
| RTOS | Linux pthreads; FreeRTOS kernel on its POSIX simulator port | Real schedulers, not real-time hardware |

## Architecture

```
                         CAN (classic, 8-byte frames, counter + CRC-8)
 +------------------------+    BMS_Thermal 0x120, TMS_Sensors 0x121,     +------------------------+
 |  plant-node / sil_run  |    MCU_Thermal 0x122, VCU_ThermalReq 0x110   |  TMS ECU (tms-ecu)     |
 |                        | -------------------------------------------> |                        |
 |  plant: battery loop   |                                              |  comm task 10 ms       |
 |  + motor loop (RK4)    |    TMS_Command 0x300 (chiller/heater, pumps, |   rx monitor, decode   |
 |  vehicle + cycles      | <-------------------------------------------  |  fast task 100 ms      |
 |  BMS / VCU / MCU nodes |    fan), TMS_Limits 0x301 (power limits),    |   faults, modes,       |
 |  fault injection       |    TMS_Status 0x302                          |   derating             |
 +------------------------+                                              |  ctrl task 1 s         |
                                                                         |   PID | GS-PID | LQG | MPC
                                                                         +-----------+------------+
                                                                         os_port: POSIX (Linux, QNX)
                                                                                  or FreeRTOS
```

- `src/app/tms_app.c`: the ECU application, pure logic: input supervision,
  fault monitor, mode manager (INIT, NORMAL, DEGRADED, SAFE), derating,
  actuator scheduling, controller call. No I/O, no heap.
- `src/ctrl/controller.c`: the four control laws behind one interface.
- `src/can/tms_can.c`: message codec, CRC, receive monitor.
- `src/os/`: the task layer for POSIX and FreeRTOS. `src/app/tms_ecu.c`: the task set.
- `src/plant/`: plant model, cycles, simulated vehicle nodes (SIL only).
- `model/`: parameters (single source of truth), Python plant, controller design.
- `simulink/`: script that builds the Simulink plant, and its equivalence check.

## Results (simulated)

Full tables, plots and fault runs: [docs/sil-results.md](docs/sil-results.md)
(generated by `scripts/make_results.py`). The headline numbers, as RMS error
of the hottest cell from the setpoint after the first 10 minutes:

| Scenario | PID | Gain-scheduled PID | LQG | MPC |
|---|---|---|---|---|
| urban_hot (35 °C) | 0.35 K | 0.47 K | 0.08 K | 0.08 K |
| highway_hot (40 °C) | 0.83 K | 0.76 K | 0.32 K | 0.32 K |
| track_hot (140 kW laps) | 0.17 K | 0.28 K | 0.10 K | 0.10 K |
| sp_steps (setpoint 30/26 °C) | 1.88 K | 1.79 K | 1.98 K | 1.98 K |

![track_hot](docs/img/track_hot.png)

What the runs show (details in [docs/controller-design.md](docs/controller-design.md)):

1. **LQG and MPC reject heat-load changes 2 to 4 times better than the PIDs**,
   because they also use the coolant temperature and estimate the heat load.
2. **MPC holds the same temperature as LQG with 2 to 3 times less actuator
   movement** (its move penalty), which is easier on the compressor.
   Without a preview of the route or a planned charge, it has nothing else to gain.
3. **When the chiller or heater is at its limit, the controller does not
   matter.** Fast charging at 38 °C and a -10 °C cold start look the same with
   all four; the time to 80 % SOC is 1332 to 1333 s for each.
4. **Gain scheduling** helps in the setpoint steps (best RMS, 15 % less energy
   than fixed PID) and slightly hurts regulation at low pump flow.
5. **Faults:** every injected fault is detected (pump 2.2 s, out-of-range
   0.2 s, lost or corrupted BMS frames 0.4 to 0.5 s, stuck sensor 30 s), the
   ECU goes DEGRADED with limp limits, and the coolant-based fallback keeps
   the pack within about 1.2 K RMS of the setpoint.
6. **Cost:** the MPC step takes about 9 µs on average on the x86 build host;
   the others well under 1 µs. Pi 4 numbers are still to be measured.

## Quick start (Linux)

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

`ctest` runs: the unit and SIL tests (`tms_tests`), C vs Python plant, DBC vs
codec (needs `pip install cantools`), Simulink block equations (needs
`octave-cli`), generated headers up to date, and the 42 s real-time
two-process check. Tests whose tool is missing are skipped at configure time.

Run the SIL comparison and rebuild the results page:

```
./build/sil_run --list
./build/sil_run --scenario track_hot --ctrl all
python3 scripts/make_results.py build
```

Run the ECU and the simulated vehicle as two real-time processes (two terminals):

```
./build/tms-ecu --bus udp:47000:0 --ctrl mpc
```
```
./build/plant-node --bus udp:47000:1 --scenario track_hot
```

On SocketCAN, use `--bus socketcan:vcan0` for both after `scripts/setup-vcan.sh`.
The FreeRTOS build: `cmake -S . -B build-frt -DTMS_FREERTOS=ON` (fetches the
pinned FreeRTOS kernel), then `build-frt/tms-ecu-freertos` with the same options.

Change a parameter or a weight in `model/tms_params.py`, then run
`python3 model/design.py` to regenerate the gains, the C parameter header and
the Simulink parameters (a test fails if you forget).

## Documents

| Document | What it covers |
|---|---|
| [docs/functional-spec.md](docs/functional-spec.md) | Modes, requirements with IDs and their tests, derating tables, fault list and reactions, timing |
| [docs/hara.md](docs/hara.md) | Hazards, S/E/C ratings, ASILs, safety goals, functional safety requirements, gaps |
| [docs/can-interface.md](docs/can-interface.md), [dbc/tms.dbc](dbc/tms.dbc) | IDs, layouts, units, byte order, timing, CRC/counter, timeouts and error handling |
| [docs/plant-model.md](docs/plant-model.md) | Plant equations, parameters, cycles, simplifications |
| [docs/controller-design.md](docs/controller-design.md) | How each controller was designed and what the comparison shows |
| [docs/rtos.md](docs/rtos.md) | Task set, POSIX and FreeRTOS ports, QNX build and Pi 4 steps, QNX-specific code explained |
| [docs/sil-results.md](docs/sil-results.md) | All SIL results (generated) |
| [docs/generated/design-report.md](docs/generated/design-report.md) | Gains, eigenvalues, Hessian condition (generated) |
| [simulink/README.md](simulink/README.md) | The Simulink model and how to check it |

## Decisions and why

- **One thermal MV (chiller positive, heater negative) for all four
  controllers, with pumps and fan on shared laws.** This keeps the comparison
  about the control law, not about who got more actuators.
- **The plant is in C as well as Simulink.** SIL needs the plant next to the
  ECU code without MATLAB; the Python copy is the reference that both are
  tested against.
- **MPC solver: fixed-iteration accelerated projected gradient**, not a
  general QP library: no heap, no data-dependent iteration count, so its run
  time is fixed, which is what an ECU scheduler needs. The Hessian's
  condition number (4.9) is low enough for 60 iterations.
- **LQG and MPC estimate two disturbance states**, one per measurement, which
  makes them offset-free without an integrator.
- **A terminal cost on the MPC.** The first version without it tracked 5 to
  8 times worse than LQG because its 120 s horizon was too short for the
  pack; with the Riccati terminal cost it matches LQG unconstrained.
- **The ECU keeps cooling when the cell sensor is lost** (coolant-based
  fallback) but never heats blind, and refuses all charging, since the pack
  could be too cold to charge.
- **The KF starts from the measured coolant temperature**, not the cell
  temperature: starting both at the cell temperature dumped a large false
  heat flow into the disturbance estimate and made LQG heat a hot pack for
  the first seconds (found by a unit test).

## Hardware-dependent checks not done

- Anything on a real ECU, MCU board or the Pi 4 (QNX build and run, timing).
- Physical CAN: bit rate, transceiver, termination, bus load.
- SocketCAN `vcan0` (no vcan module in the cloud VM; the CI job and the Pi
  steps will cover it).
- The Simulink model itself (needs MATLAB).
- Any real battery, coolant loop, chiller or sensor: the parameters are
  plausible, not measured, so the controller ranking holds for this model.

## Selected versions

| Component | Version |
|---|---|
| FreeRTOS-Kernel | `main` @ c47de1b5fa835d94dca33d393ff0cd9a24fa4945 (2026-11-30), POSIX simulator port |
| QNX | SDP 8.0 toolchain file from the cluster project; SocketCAN from github.com/qnx/socketcan @ 14933748 |
| Build host | Ubuntu 24.04, gcc 13.3, clang 18.1, CMake 3.28, Python 3.13, NumPy 2.5, SciPy 1.18, cantools, GNU Octave (Ubuntu package) |
