#include "power_limit.h"

#include <stdio.h>

static int g_failures;

static void ExpectTrue(int cond, const char *msg)
{
    if (!cond) {
        g_failures++;
        printf("FAIL: %s\n", msg);
    }
}

int main(void)
{
    PwrLimit_Trip_t t;

    PwrLimit_TripReset(&t);
    ExpectTrue(PwrLimit_OutputMw(30000U, 5000U) == 150000U, "30 V x 5 A = 150 W");

    /* Full 150 W at 30 V never trips. */
    for (uint32_t ms = 0U; ms < 5000U; ms += 10U) {
        ExpectTrue(!PwrLimit_TripUpdate(&t, ms, 30000U, 5000U), "150 W must not trip");
    }

    /* 165 W: trips only after 200 ms. */
    PwrLimit_TripReset(&t);
    ExpectTrue(!PwrLimit_TripUpdate(&t, 1000U, 30000U, 5500U), "first sample arms");
    ExpectTrue(!PwrLimit_TripUpdate(&t, 1150U, 30000U, 5500U), "150 ms not yet");
    ExpectTrue(PwrLimit_TripUpdate(&t, 1200U, 30000U, 5500U), "200 ms trips");

    /* A short spike that returns below the limit re-arms the timer. */
    PwrLimit_TripReset(&t);
    (void)PwrLimit_TripUpdate(&t, 0U, 30000U, 5500U);
    (void)PwrLimit_TripUpdate(&t, 150U, 30000U, 4000U);
    ExpectTrue(!PwrLimit_TripUpdate(&t, 250U, 30000U, 5500U), "spike re-arms");
    ExpectTrue(!PwrLimit_TripUpdate(&t, 400U, 30000U, 5500U), "150 ms after re-arm");
    ExpectTrue(PwrLimit_TripUpdate(&t, 450U, 30000U, 5500U), "200 ms after re-arm");

    /* Tick wrap-around. */
    PwrLimit_TripReset(&t);
    (void)PwrLimit_TripUpdate(&t, 0xFFFFFF00U, 30000U, 5500U);
    ExpectTrue(PwrLimit_TripUpdate(&t, 0x00000010U, 30000U, 5500U), "wrap trips");

    if (g_failures == 0) {
        printf("test_power_limit: OK\n");
    }
    return (g_failures == 0) ? 0 : 1;
}
