#ifndef POWER_LIMIT_H
#define POWER_LIMIT_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Output overpower cut-out (HAL-free, host-testable).
 *
 * The full 0-30 V x 0-5 A range is allowed (up to 150 W), the current limit
 * itself is enforced by the analogue CC loop on G0.  As an independent
 * second layer G4 cuts the output (POWER_KILL) when the G0 telemetry shows
 * Vout * Iout above PWR_LIMIT_TRIP_MW for PWR_LIMIT_TRIP_MS, which can only
 * happen when the CC loop or its setpoint is wrong.
 */

#ifndef PWR_LIMIT_TRIP_MW
#define PWR_LIMIT_TRIP_MW        160000U
#endif

#ifndef PWR_LIMIT_TRIP_MS
#define PWR_LIMIT_TRIP_MS        200U
#endif

static inline uint32_t PwrLimit_OutputMw(uint32_t v_mv, uint32_t i_ma)
{
    return (uint32_t)(((uint64_t)v_mv * (uint64_t)i_ma) / 1000ULL);
}

typedef struct {
    bool over;
    uint32_t over_since_ms;
} PwrLimit_Trip_t;

static inline void PwrLimit_TripReset(PwrLimit_Trip_t *t)
{
    t->over = false;
    t->over_since_ms = 0U;
}

/* Feed one telemetry sample; true when the output must be cut. */
static inline bool PwrLimit_TripUpdate(PwrLimit_Trip_t *t, uint32_t now_ms,
                                       uint32_t vout_mv, uint32_t iout_ma)
{
    if (PwrLimit_OutputMw(vout_mv, iout_ma) <= PWR_LIMIT_TRIP_MW) {
        t->over = false;
        return false;
    }
    if (!t->over) {
        t->over = true;
        t->over_since_ms = now_ms;
        return false;
    }
    return (uint32_t)(now_ms - t->over_since_ms) >= PWR_LIMIT_TRIP_MS;
}

#endif /* POWER_LIMIT_H */
