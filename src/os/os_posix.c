/* os_posix.c - os_port on POSIX threads (Linux, QNX Neutrino 8). */
#define _GNU_SOURCE
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "os_port.h"

#define OS_MAX_TASKS 8

struct os_mutex {
    pthread_mutex_t m;
};

static os_task_t *g_tasks[OS_MAX_TASKS];
static int g_n;
static volatile sig_atomic_t g_run = 1;

uint64_t os_now_us(void)
{
    struct timespec ts;
    (void)clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ull + (uint64_t)ts.tv_nsec / 1000ull;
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

static void add_ns(struct timespec *ts, uint64_t ns)
{
    ts->tv_nsec += (long)(ns % 1000000000ull);
    ts->tv_sec += (time_t)(ns / 1000000000ull);
    if (ts->tv_nsec >= 1000000000L) {
        ts->tv_nsec -= 1000000000L;
        ts->tv_sec++;
    }
}

static void *task_main(void *arg)
{
    os_task_t *t = arg;
    if (t->period_ms == 0u) {
        t->fn(t->arg);
        return NULL;
    }
    struct timespec next;
    (void)clock_gettime(CLOCK_MONOTONIC, &next);
    const uint64_t period_ns = (uint64_t)t->period_ms * 1000000ull;
    while (g_run) {
        const uint64_t t0 = os_now_us();
        t->fn(t->arg);
        const uint64_t dt = os_now_us() - t0;
        if (dt > t->max_exec_us) {
            t->max_exec_us = (uint32_t)dt;
        }
        t->runs++;
        add_ns(&next, period_ns);
        struct timespec now;
        (void)clock_gettime(CLOCK_MONOTONIC, &now);
        const int64_t late_ns = (int64_t)(now.tv_sec - next.tv_sec) * 1000000000LL + (now.tv_nsec - next.tv_nsec);
        if (late_ns > (int64_t)period_ns) {
            t->overruns++;
            next = now; /* re-base instead of running a burst of late periods */
            continue;
        }
        /* QNX defines TIMER_ABSTIME as an unsigned 0x80000000; the cast keeps
         * -Werror quiet there and changes nothing on Linux (value 1). */
        while (clock_nanosleep(CLOCK_MONOTONIC, (int)TIMER_ABSTIME, &next, NULL) == EINTR && g_run) {
        }
    }
    return NULL;
}

int os_run(void)
{
    pthread_t th[OS_MAX_TASKS];
    int rt_ok = 1;
    for (int i = 0; i < g_n; i++) {
        pthread_attr_t at;
        pthread_attr_init(&at);
        /* Try a real-time FIFO priority; fall back to normal scheduling when
         * the process lacks the privilege (normal user on Linux). */
        struct sched_param sp;
        memset(&sp, 0, sizeof sp);
        sp.sched_priority = 10 + g_tasks[i]->priority;
        pthread_attr_setinheritsched(&at, PTHREAD_EXPLICIT_SCHED);
        pthread_attr_setschedpolicy(&at, SCHED_FIFO);
        pthread_attr_setschedparam(&at, &sp);
        int rc = pthread_create(&th[i], &at, task_main, g_tasks[i]);
        if (rc == EPERM) {
            rt_ok = 0;
            pthread_attr_setinheritsched(&at, PTHREAD_INHERIT_SCHED);
            rc = pthread_create(&th[i], &at, task_main, g_tasks[i]);
        }
        pthread_attr_destroy(&at);
        if (rc != 0) {
            fprintf(stderr, "os: cannot start task %s: %s\n", g_tasks[i]->name, strerror(rc));
            g_run = 0;
            for (int j = 0; j < i; j++) {
                pthread_join(th[j], NULL);
            }
            return -1;
        }
    }
    fprintf(stderr, "os: %d tasks started (%s scheduling)\n", g_n, rt_ok ? "SCHED_FIFO" : "normal");
    for (int i = 0; i < g_n; i++) {
        pthread_join(th[i], NULL);
    }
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
    os_mutex_t *m = calloc(1, sizeof *m); /* once, at start-up */
    if (m != NULL) {
        pthread_mutexattr_t a;
        pthread_mutexattr_init(&a);
        /* priority inheritance: the 10 ms comm task must not wait behind a
         * preempted 1 s control task holding the lock */
        pthread_mutexattr_setprotocol(&a, PTHREAD_PRIO_INHERIT);
        pthread_mutex_init(&m->m, &a);
        pthread_mutexattr_destroy(&a);
    }
    return m;
}

void os_mutex_lock(os_mutex_t *m)
{
    pthread_mutex_lock(&m->m);
}

void os_mutex_unlock(os_mutex_t *m)
{
    pthread_mutex_unlock(&m->m);
}
