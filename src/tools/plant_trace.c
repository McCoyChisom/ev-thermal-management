/* plant_trace.c - run the C plant open loop on a fixed input profile and
 * print the states, for tests/check_plant_equivalence.py. The same profile is
 * defined in that script; keep the two in step. */
#include <stdio.h>
#include <string.h>

#include "plant.h"

static void profile(double t, plant_input_t *u)
{
    memset(u, 0, sizeof *u);
    u->t_amb = 35.0;
    u->p_batt = (t < 300.0) ? 120000.0 : ((t < 600.0) ? -60000.0 : 20000.0);
    u->q_cmd = (t < 100.0) ? 0.0 : ((t < 500.0) ? 6500.0 : -3000.0);
    u->mdot_b_cmd = (t < 200.0) ? 0.05 : 0.25;
    u->mdot_m_cmd = (t < 400.0) ? 0.1 : 0.3;
    u->fan = (t < 350.0) ? 0.2 : 0.9;
    u->p_loss_m = (t < 300.0) ? 9000.0 : 1500.0;
    u->v = (t < 300.0) ? 30.0 : 10.0;
}

int main(void)
{
    plant_state_t s;
    plant_init(&s, 30.0, 0.6);
    plant_input_t u;
    printf("t");
    for (int i = 0; i < PX_N; i++) {
        printf(",x%d", i);
    }
    printf("\n");
    for (int k = 0; k <= 9000; k++) {
        const double t = k * 0.1;
        if (k % 50 == 0) {
            printf("%.1f", t);
            for (int i = 0; i < PX_N; i++) {
                printf(",%.9g", s.x[i]);
            }
            printf("\n");
        }
        profile(t, &u);
        plant_step(&s, &u, 0.1);
    }
    return 0;
}
