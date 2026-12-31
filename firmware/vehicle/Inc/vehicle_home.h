#ifndef VEHICLE_HOME_H
#define VEHICLE_HOME_H

#include <stdint.h>

/* Logical requests only. HOLD must never be mapped to dropping lift torque. */
typedef enum { HOME_HOLD, HOME_SEEK, HOME_BACKOFF, HOME_CREEP } HomeOutput;
typedef enum {
    HOME_IDLE, HOME_SEEKING, HOME_CONTACT, HOME_RELEASING, HOME_CLEAR,
    HOME_RETURNING, HOME_VERIFYING, HOME_READY, HOME_LOCKED
} HomePhase;
typedef enum {
    HOME_OK, HOME_CONFIG, HOME_ESTOP, HOME_PERMIT, HOME_SUPPORT, HOME_SENSOR,
    HOME_STALE, HOME_FAR_LIMIT, HOME_TIMEOUT, HOME_TRAVEL, HOME_DIRECTION,
    HOME_STALLED, HOME_UNSTABLE
} HomeFault;
typedef enum { HOME_LIFT = 1, HOME_SLIDE = 2 } HomeAxis;

typedef struct {
    uint32_t sample_ms;  /* Oldest observation, not the time of this call. */
    int32_t position;    /* Counts increase away from home. */
    uint8_t valid;       /* Includes positive confirmation of line integrity. */
    uint8_t near_limit, far_limit, permitted, support_confirmed, estop;
} HomeInput;

typedef struct {
    HomeAxis axis;
    HomePhase phase;
    HomeFault fault;
    uint32_t span, release_span, started_ms, last_sample_ms, progress_ms;
    int32_t origin, last_position, zero;
    uint8_t last_near, start_released;
} VehicleHome;

/* Both travel budgets are explicit, in encoder counts. No hardware defaults. */
void vehicle_home_init(VehicleHome *home, HomeAxis axis, uint32_t span, uint32_t release_span);
/* After init the local start request must first be low and then high.
   Continue ticking in READY to guard the stationary axis until handoff. */
HomeOutput vehicle_home_tick(VehicleHome *home, uint32_t now, const HomeInput *in, int start);

#endif
