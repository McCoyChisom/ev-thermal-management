/* os_freertos.c - os_port on FreeRTOS.
 *
 * Built here against the FreeRTOS POSIX simulator port (tms-ecu-freertos):
 * the kernel, scheduler, priorities, vTaskDelayUntil periods and mutexes are
 * the real FreeRTOS kernel, but the "CPU" is a Linux process. os_now_us uses
 * the host clock in the simulator build (TMS_FREERTOS_SIM); an MCU port would
 * read a hardware timer (e.g. the Cortex-M DWT cycle counter) instead.
 */
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>

#include "FreeRTOS.h"
#include "os_port.h"
#include "semphr.h"
#include "task.h"

#if defined(TMS_FREERTOS_SIM)
#include <time.h>
#endif

#define OS_MAX_TASKS 8

struct os_mutex {
    SemaphoreHandle_t h;
};

static os_task_t *g_tasks[OS_MAX_TASKS];
static int g_n;
static volatile int g_run = 1;

uint64_t os_now_us(void)
{
#if defined(TMS_FREERTOS_SIM)
    struct timespec ts;
    (void)clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ull + (uint64_t)ts.tv_nsec / 1000ull;
#else
    return (uint64_t)xTaskGetTickCount() * (1000000ull / configTICK_RATE_HZ);
#endif
}

uint32_t os_now_ms(void)
{
    return (uint32_t)(os_now_us() / 1000ull);
}

int os_init(void)
{
    g_n = 0;
    g_run = 1;
    return 0;
}

int os_task_add(os_task_t *t)
{
    if (g_n >= OS_MAX_TASKS) {
        return -1;
    }
    g_tasks[g_n++] = t;
    return 0;
}

static void task_main(void *arg)
{
    os_task_t *t = arg;
    TickType_t last = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(t->period_ms);
    while (g_run) {
        const uint64_t t0 = os_now_us();
        t->fn(t->arg);
        const uint64_t dt = os_now_us() - t0;
        if (dt > t->max_exec_us) {
            t->max_exec_us = (uint32_t)dt;
        }
        t->runs++;
        /* xTaskDelayUntil returns pdFALSE when the next wake time had already
         * passed, i.e. the task overran its period */
        if (xTaskDelayUntil(&last, period) == pdFALSE) {
            t->overruns++;
            last = xTaskGetTickCount();
        }
    }
    /* the first task to see the stop request ends the scheduler */
    vTaskEndScheduler();
    vTaskDelete(NULL);
}

int os_run(void)
{
    for (int i = 0; i < g_n; i++) {
        /* FreeRTOS priorities: 0 is idle; map 1..10 straight through */
        if (xTaskCreate(task_main, g_tasks[i]->name, 4096, g_tasks[i], (UBaseType_t)g_tasks[i]->priority,
                        NULL) != pdPASS) {
            fprintf(stderr, "os: cannot create task %s\n", g_tasks[i]->name);
            return -1;
        }
    }
    fprintf(stderr, "os: %d FreeRTOS tasks created, starting scheduler\n", g_n);
    vTaskStartScheduler();
    return 0;
}

void os_stop(void)
{
    g_run = 0;
}

bool os_running(void)
{
    return g_run != 0;
}

os_mutex_t *os_mutex_create(void)
{
    os_mutex_t *m = pvPortMalloc(sizeof *m);
    if (m != NULL) {
        m->h = xSemaphoreCreateMutex(); /* FreeRTOS mutexes inherit priority */
        if (m->h == NULL) {
            vPortFree(m);
            return NULL;
        }
    }
    return m;
}

void os_mutex_lock(os_mutex_t *m)
{
    (void)xSemaphoreTake(m->h, portMAX_DELAY);
}

void os_mutex_unlock(os_mutex_t *m)
{
    (void)xSemaphoreGive(m->h);
}

void vAssertCalled(const char *file, unsigned long line)
{
    fprintf(stderr, "FreeRTOS assert %s:%lu\n", file, line);
    abort();
}
