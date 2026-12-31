#include "vehicle_axis.h"
#include <string.h>

#define AXIS_SAMPLE_MS 30U
#define AXIS_SETTLE_MS 20U
#define AXIS_STALL_MS 150U
#define AXIS_TIMEOUT_MS 4000U

static VehicleAxisOutput lock(VehicleAxis *axis, VehicleAxisFault fault)
{
    axis->phase = AXIS_LOCKED;
    axis->fault = fault;
    axis->pending = 0U;
    return AXIS_HOLD;
}

void vehicle_axis_init(VehicleAxis *axis, VehicleAxisKind kind, int32_t span, int32_t tolerance)
{
    memset(axis, 0, sizeof *axis);
    axis->kind = kind;
    axis->span = span;
    axis->tolerance = tolerance;
    if ((kind != AXIS_LIFT && kind != AXIS_SLIDE) || span <= 0 || tolerance < 0 ||
        tolerance > span / 2)
        (void)lock(axis, AXIS_CONFIG);
}

int vehicle_axis_request(VehicleAxis *axis, int32_t target)
{
    if (axis->phase == AXIS_LOCKED) return 0;
    if (target < 0 || target > axis->span) {
        (void)lock(axis, AXIS_RANGE);
        return 0;
    }
    if (axis->pending && axis->target == target) return 1;
    axis->target = target;
    axis->pending = 1U;
    if (axis->phase == AXIS_IDLE) axis->fault = AXIS_OK;
    else if (axis->phase != AXIS_MOVING && axis->phase != AXIS_SETTLING &&
             axis->phase != AXIS_HOLDING) axis->phase = AXIS_IDLE;
    axis->fault = AXIS_OK;
    return 1;
}

void vehicle_axis_cancel(VehicleAxis *axis)
{
    if (axis->phase == AXIS_LOCKED) return;
    axis->pending = 0U;
    axis->phase = AXIS_IDLE;
    axis->fault = AXIS_OK;
}

static VehicleAxisOutput validate(VehicleAxis *axis, uint32_t now,
                                  const VehicleAxisInput *in)
{
    if (in->estop) return lock(axis, AXIS_ESTOP);
    if (in->permitted != 1U) return lock(axis, AXIS_PERMIT);
    if (axis->kind == AXIS_LIFT && in->support_confirmed != 1U)
        return lock(axis, AXIS_SUPPORT);
    if (in->valid != 1U || in->homed != 1U || in->near_limit > 1U || in->far_limit > 1U ||
        (in->near_limit && in->far_limit))
        return lock(axis, in->homed ? AXIS_SENSOR : AXIS_NOT_HOMED);
    if (now - in->sample_ms > AXIS_SAMPLE_MS) return lock(axis, AXIS_STALE);
    if (in->position < 0 || in->position > axis->span) return lock(axis, AXIS_TRAVEL);
    return AXIS_HOLD;
}

VehicleAxisOutput vehicle_axis_tick(VehicleAxis *axis, uint32_t now,
                                    const VehicleAxisInput *in)
{
    if (axis->phase == AXIS_LOCKED) return AXIS_HOLD;
    if (!axis->pending) return AXIS_HOLD;
    VehicleAxisOutput safe = validate(axis, now, in);
    if (axis->phase == AXIS_LOCKED) return safe;
    if (axis->phase == AXIS_IDLE) {
        axis->phase = AXIS_MOVING;
        axis->started_ms = now;
        axis->progress_ms = in->sample_ms;
        axis->last_position = in->position;
    }
    if (now - axis->started_ms >= AXIS_TIMEOUT_MS)
        return lock(axis, AXIS_TIMEOUT);

    int32_t error = axis->target - in->position;
    int32_t distance = error < 0 ? -error : error;
    if (distance <= axis->tolerance) {
        if (axis->phase != AXIS_SETTLING && axis->phase != AXIS_HOLDING) {
            axis->phase = AXIS_SETTLING;
            axis->settle_ms = in->sample_ms;
        }
        if (axis->phase == AXIS_SETTLING && in->sample_ms - axis->settle_ms >= AXIS_SETTLE_MS)
            axis->phase = AXIS_HOLDING;
        return AXIS_HOLD;
    }
    axis->phase = AXIS_MOVING;
    axis->settle_ms = in->sample_ms;
    if (in->position != axis->last_position) {
        axis->last_position = in->position;
        axis->progress_ms = in->sample_ms;
    } else if (in->sample_ms - axis->progress_ms >= AXIS_STALL_MS) {
        return lock(axis, AXIS_STALLED);
    }
    if (error < 0) {
        if (in->near_limit) return lock(axis, AXIS_LIMIT);
        return AXIS_MOVE_NEGATIVE;
    }
    if (in->far_limit) return lock(axis, AXIS_LIMIT);
    return AXIS_MOVE_POSITIVE;
}
