# RTOS builds: QNX (POSIX) and FreeRTOS

The ECU application (`tms_app`, controllers, CAN codec) is plain C11 with no
OS calls. A thin port layer (`src/os/os_port.h`) gives it periodic tasks, a
mutex and a clock. Two ports exist:

| Port | File | Builds | Runs where | Status |
|---|---|---|---|---|
| POSIX | `src/os/os_posix.c` | `tms-ecu` | Linux; QNX Neutrino 8 | **Linux: run** (cloud VM, against `plant-node` over the UDP bus). **QNX: not built or run yet** |
| FreeRTOS | `src/os/os_freertos.c` | `tms-ecu-freertos` | FreeRTOS POSIX simulator port on Linux | **Run** (cloud VM, against `plant-node` over the UDP bus) |

## Task set (both ports)

| Task | Period | Priority | Work |
|---|---|---|---|
| comm | 10 ms | 9 | drain CAN receive, hand frames to the application |
| fast | 100 ms | 8 | supervision, faults, modes, derating; send TMS_Command and TMS_Limits |
| ctrl | 1000 ms | 6 | control law; send TMS_Status; one log line |

On POSIX each task is a thread that tries `SCHED_FIFO` (falls back to normal
scheduling without the privilege) and sleeps with
`clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)` to the next period, so
periods do not drift. A late period is counted as an overrun and the schedule
re-bases instead of running a burst of catch-up periods. The mutex uses
priority inheritance so the 10 ms task never waits behind a preempted 1 s task.

On FreeRTOS each task uses `xTaskDelayUntil`; its return value says when the
wake time had already passed, which is counted as an overrun. FreeRTOS mutexes
inherit priority by design.

## Measured on the cloud build host (Linux x86-64 VM), 2026-12-09

`tms-ecu` (POSIX, SCHED_FIFO, running as root in the container), 42 s,
MPC controller, `plant-node` on the UDP bus going silent at 30 s:

```
task comm  period   10 ms runs   4201 overruns 0 max exec 178 us
task fast  period  100 ms runs    420 overruns 0 max exec 1782 us
task ctrl  period 1000 ms runs     42 overruns 0 max exec 1724 us
```

`tms-ecu-freertos` (FreeRTOS kernel c47de1b5 on the POSIX simulator port),
25 s, LQG controller:

```
task comm  period   10 ms runs   2254 overruns 0 max exec 205 us
task fast  period  100 ms runs    226 overruns 0 max exec 187 us
task ctrl  period 1000 ms runs     23 overruns 0 max exec 118 us
```

The FreeRTOS simulator's tick runs about 10 % slow against wall time on this
VM (the 1 s task ran every ~1.1 s). That is a property of the simulator port
(ticks come from host signals), not of the ECU code. Neither machine is a
real-time target; these numbers show the task set works, not its timing on an
ECU. Max exec times include the first-call and logging outliers of a shared VM.

## Building and running on the Pi 4 with QNX 8.0 (not done yet)

Same setup as the instrument cluster: SDP 8.0 in `~/qnx800` on the Ubuntu
laptop, the Pi at `qnxpi.local`. First put this project on the laptop at
`~/qnxwork/ev-thermal-management`. Then run these on the **laptop**
(`som@...$`), one at a time, from that folder:

```
source ~/qnx800/qnxsdp-env.sh
```
```
cmake -S . -B build-qnx -DCMAKE_TOOLCHAIN_FILE=cmake/qnx-aarch64le.cmake -DTMS_QNX_SOCKETCAN_DIR=$HOME/qnxwork/socketcan
```
```
cmake --build build-qnx
```
```
ssh qnxuser@qnxpi.local "mkdir -p ~/evtm"
```
```
scp build-qnx/tms-ecu build-qnx/plant-node build-qnx/tms_tests scripts/rt_sil_check.sh qnxuser@qnxpi.local:~/evtm/
```

Then on the **Pi** (`[qnxuser@qnxpi ~]$`):

```
cd ~/evtm && ./tms_tests
```
```
sh rt_sil_check.sh . udp
```

With the cluster's SocketCAN stack up (and its leak-fixed `mods-can.so`,
see the cluster's docs/qnx.md), the same check runs on `vcan0`:

```
sh rt_sil_check.sh . socketcan vcan0
```

`TMS_QNX_SOCKETCAN_DIR` must point at a checkout of github.com/qnx/socketcan
(for `<hw/socketcan.h>`). Without it the QNX build still works but only with
the UDP bus. The cluster build already cloned it to `~/qnxwork/socketcan` (commit 14933748).

### QNX-specific code, and why

- **`(int)TIMER_ABSTIME` in `os_posix.c`.** `clock_nanosleep` takes the flag
  as an `int`. QNX defines `TIMER_ABSTIME` as the unsigned value 0x80000000, so
  with `-Werror` the implicit conversion stops the build (this is the same
  fix as in the cluster's `platform.c`). The cast makes the conversion explicit;
  on Linux the value is 1 and nothing changes.
- **`poll()` before every read in `can_bus.c`.** On the Pi, QNX's SocketCAN
  module blocked in `read()` on a socket set to non-blocking (found during the
  cluster bring-up and reported to QNX). Polling first with a zero timeout
  means the 10 ms task can never hang in `read()`. On Linux it costs one extra
  system call per frame.
- **`<hw/socketcan.h>` and `ifr_ifru.ifru_index`.** QNX's SocketCAN keeps the
  Linux API but in a different header, and its `struct ifreq` names the
  interface index differently.
- **`libsocket`.** QNX keeps the socket functions in a separate library;
  CMake links it for QNX builds.
- **`_QNX_SOURCE`.** QNX hides POSIX extensions under `-std=c11` unless asked.

## Moving FreeRTOS to a microcontroller

`os_freertos.c` only needs `os_now_us` changed (a hardware timer, e.g. the
Cortex-M DWT cycle counter, instead of the host clock) and a CAN driver in
place of `can_bus.c`. `FreeRTOSConfig.h` would need the target's tick,
priorities and heap. Not attempted: there is no MCU board in this project yet.
