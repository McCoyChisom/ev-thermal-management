/* test_main.c - harness + test registry. Run: tms_tests [filter-substring] */
#include <string.h>

#include "test.h"

int g_test_failures;
int g_test_checks;

int test_run_all(const test_case_t *cases, int n, const char *filter)
{
    int failed_cases = 0;
    int run = 0;
    for (int i = 0; i < n; i++) {
        if (filter != NULL && strstr(cases[i].name, filter) == NULL) {
            continue;
        }
        const int before = g_test_failures;
        cases[i].fn();
        run++;
        const int ok = g_test_failures == before;
        printf("[%s] %s\n", ok ? "PASS" : "FAIL", cases[i].name);
        if (!ok) {
            failed_cases++;
        }
    }
    printf("\n%d test cases, %d checks, %d failed cases\n", run, g_test_checks, failed_cases);
    return failed_cases == 0 && run > 0 ? 0 : 1;
}

#define T(x) void x(void);
#include "test_list.h"
#undef T

static const test_case_t k_cases[] = {
#define T(x) {#x, x},
#include "test_list.h"
#undef T
};

int main(int argc, char **argv)
{
    return test_run_all(k_cases, (int)(sizeof k_cases / sizeof k_cases[0]), argc > 1 ? argv[1] : NULL);
}
