#include "vehicle_home.h"
#include <string.h>

/* Offline candidates. Travel is bounded independently of the timers. */
#define SAMPLE_MS 30U
#define SETTLE_MS 20U
#define STALL_MS 150U
#define HOME_MS 4000U

static HomeOutput lock(VehicleHome *home, HomeFault fault)
{
    home->phase = HOME_LOCKED;
    home->fault = fault;
    return HOME_HOLD;
}

void vehicle_home_init(VehicleHome *home, HomeAxis axis, uint32_t span, uint32_t release_span)
{
    memset(home, 0, sizeof *home);
    home->axis = axis;
    home->span = span;
    home->release_span = release_span;
    if ((axis != HOME_LIFT && axis != HOME_SLIDE) || !release_span || release_span >= span)
        lock(home, HOME_CONFIG);
}

static void enter(VehicleHome *home, HomePhase phase, const HomeInput *in)
{
    home->phase = phase;
    home->progress_ms = in->sample_ms;
    home->last_position = home->origin = in->position;
}

HomeOutput vehicle_home_tick(VehicleHome *home, uint32_t now, const HomeInput *in, int start)
{
    if (home->phase == HOME_LOCKED) return HOME_HOLD;
    if (in->estop) return lock(home, HOME_ESTOP);
    if (!home->span) return lock(home, HOME_CONFIG);
    if (home->phase == HOME_IDLE) {
        if (!start) home->start_released = 1U;
        if (!home->start_released || !start) return HOME_HOLD;
    }
    if (in->permitted != 1U) return lock(home, HOME_PERMIT);
    if (home->axis == HOME_LIFT && in->support_confirmed != 1U) return lock(home, HOME_SUPPORT);
    if (in->valid != 1U || in->near_limit > 1U || in->far_limit > 1U ||
        (in->near_limit && in->far_limit)) return lock(home, HOME_SENSOR);
    if (in->far_limit) return lock(home, HOME_FAR_LIMIT);
    if (now - in->sample_ms > SAMPLE_MS ||
        (home->phase != HOME_IDLE && now - home->last_sample_ms > SAMPLE_MS))
        return lock(home, HOME_STALE);

    if (home->phase == HOME_IDLE) {
        home->started_ms = now;
        enter(home, HOME_SEEKING, in);
    } else if (in->sample_ms == home->last_sample_ms) {
        /* A cached sample cannot confirm a switch edge or show new motion. */
        if (in->position != home->last_position || in->near_limit != home->last_near)
            return lock(home, HOME_SENSOR);
    } else if (in->sample_ms - home->last_sample_ms > SAMPLE_MS) {
        return lock(home, HOME_STALE);
    }
    home->last_sample_ms = in->sample_ms;
    home->last_near = in->near_limit;
    if (home->phase != HOME_READY && now - home->started_ms >= HOME_MS)
        return lock(home, HOME_TIMEOUT);

    if (home->phase == HOME_CONTACT || home->phase == HOME_CLEAR ||
        home->phase == HOME_VERIFYING || home->phase == HOME_READY) {
        if (in->near_limit != (home->phase != HOME_CLEAR) || in->position != home->origin)
            return lock(home, HOME_UNSTABLE);
        if (home->phase != HOME_READY && in->sample_ms - home->progress_ms >= SETTLE_MS) {
            if (home->phase == HOME_CLEAR) {
                enter(home, HOME_RETURNING, in);
                return HOME_CREEP;
            }
            if (home->phase == HOME_CONTACT) {
                enter(home, HOME_RELEASING, in);
                return HOME_BACKOFF;
            }
            home->zero = in->position;
            home->phase = HOME_READY;
        }
        return HOME_HOLD;
    }

    int releasing = home->phase == HOME_RELEASING;
    int64_t step = (int64_t)in->position - home->last_position;
    int64_t travel = (int64_t)in->position - home->origin;
    uint32_t budget = home->phase == HOME_SEEKING ? home->span : home->release_span;
    if (releasing ? step < 0 : step > 0) return lock(home, HOME_DIRECTION);
    if ((releasing ? travel : -travel) > budget) return lock(home, HOME_TRAVEL);
    if (step) {
        home->progress_ms = in->sample_ms;
        home->last_position = in->position;
    }

    /* Hold on each edge. A stuck switch cannot qualify as a new home. */
    if (releasing && !in->near_limit) {
        if (!travel) return lock(home, HOME_UNSTABLE);
        /* Never request further travel past the first observed contact if
           the switch fails during the second approach. */
        home->release_span = (uint32_t)travel;
        enter(home, HOME_CLEAR, in);
        return HOME_HOLD;
    }
    if (!releasing && in->near_limit) {
        if (home->phase == HOME_RETURNING && !travel) return lock(home, HOME_UNSTABLE);
        enter(home, home->phase == HOME_SEEKING ? HOME_CONTACT : HOME_VERIFYING, in);
        return HOME_HOLD;
    }
    if ((releasing ? travel : -travel) >= budget) return lock(home, HOME_TRAVEL);
    if (now - home->progress_ms >= STALL_MS) return lock(home, HOME_STALLED);
    if (releasing) return HOME_BACKOFF;
    return home->phase == HOME_SEEKING ? HOME_SEEK : HOME_CREEP;
}
