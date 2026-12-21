/* can_bus.h - CAN transport for the real-time SIL processes.
 *
 *   "socketcan:vcan0"  SocketCAN raw socket (Linux, or QNX with the io-sock
 *                      SocketCAN module from github.com/qnx/socketcan)
 *   "udp:47000:N"      simulated bus over loopback UDP: node N (0..3) binds
 *                      port 47000+N and sends every frame to the other three.
 *
 * Receive is non-blocking: the 10 ms comm task drains it. That keeps the
 * same code usable under the FreeRTOS POSIX simulator, where a task must not
 * block in a Linux system call.
 */
#ifndef CAN_BUS_H
#define CAN_BUS_H

#include "tms_can.h"

typedef struct can_bus can_bus_t;

can_bus_t *can_bus_open(const char *spec);
int can_bus_send(can_bus_t *b, const can_frame_t *f);
/* 1 = frame read, 0 = nothing waiting, < 0 = -errno */
int can_bus_recv(can_bus_t *b, can_frame_t *f);
void can_bus_close(can_bus_t *b);

#endif
