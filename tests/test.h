/* test.h - minimal test harness (no external dependencies, runs on QNX too). */
#ifndef TEST_H
#define TEST_H

#include <math.h>
#include <stdio.h>

extern int g_test_failures;
extern int g_test_checks;

#define CHECK(cond)                                                                                 \
    do {                                                                                            \
        g_test_checks++;                                                                            \
        if (!(cond)) {                                                                              \
            g_test_failures++;                                                                      \
            printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                              \
        }                                                                                           \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                                       \
    do {                                                                                            \
        g_test_checks++;                                                                            \
        const double a_ = (double)(a);                                                              \
        const double b_ = (double)(b);                                                              \
        if (!(fabs(a_ - b_) <= (double)(tol))) {                                                    \
            g_test_failures++;                                                                      \
            printf("    FAIL %s:%d: %s = %.6g, expected %.6g +- %.3g\n", __FILE__, __LINE__, #a, a_, \
                   b_, (double)(tol));                                                              \
        }                                                                                           \
    } while (0)

typedef void (*test_fn)(void);
typedef struct {
    const char *name;
    test_fn fn;
} test_case_t;

int test_run_all(const test_case_t *cases, int n, const char *filter);

#endif
