/* os_port.h - the little the ECU application needs from an RTOS.
 *
 * Two implementations:
 *   os_posix.c    Linux and QNX Neutrino (pthreads, SCHED_FIFO when allowed,
 *                 clock_nanosleep(TIMER_ABSTIME) periods).
 *   os_freertos.c FreeRTOS (built here on the FreeRTOS POSIX simulator port;
 *                 the same file is meant for an MCU port).
 */
#ifndef OS_PORT_H
#define OS_PORT_H

#include <stdbool.h>
#include <stdint.h>

typedef void (*os_task_fn)(void *arg);

typedef struct {
    const char *name;
    uint32_t period_ms;  /* 0 = run once (fn loops itself) */
    int priority;        /* higher = more urgent, 1..10 */
    os_task_fn fn;
    void *arg;
    /* statistics, written by the port */
    uint32_t runs;
    uint32_t overruns;   /* periods where the task started late by > 1 period */
    uint32_t max_exec_us;
} os_task_t;

int os_init(void);
int os_task_add(os_task_t *t);
/* Start all tasks; returns when os_stop() is called. */
int os_run(void);
void os_stop(void);
bool os_running(void);
uint32_t os_now_ms(void);
uint64_t os_now_us(void);

typedef struct os_mutex os_mutex_t;
os_mutex_t *os_mutex_create(void);
void os_mutex_lock(os_mutex_t *m);
void os_mutex_unlock(os_mutex_t *m);

#endif
