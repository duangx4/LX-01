#include "vehicle_tray.h"
#include <string.h>

#define TRAY_SAMPLE_MS 30U
#define TRAY_SETTLE_MS 20U
#define TRAY_STALL_MS 150U
#define TRAY_TIMEOUT_MS 2500U

static VehicleTrayOutput lock(VehicleTray *tray, VehicleTrayFault fault)
{
    tray->phase = TRAY_LOCKED;
    tray->fault = fault;
    tray->pending = 0U;
    return TRAY_HOLD;
}

void vehicle_tray_init(VehicleTray *tray, const int32_t slot_position[3], int32_t tolerance)
{
    memset(tray, 0, sizeof *tray);
    memcpy(tray->slot_position, slot_position, sizeof tray->slot_position);
    tray->tolerance = tolerance;
    if (tolerance < 0 || slot_position[0] == slot_position[1] ||
        slot_position[0] == slot_position[2] || slot_position[1] == slot_position[2])
        (void)lock(tray, TRAY_CONFIG);
}

int vehicle_tray_request(VehicleTray *tray, uint8_t slot)
{
    if (tray->phase == TRAY_LOCKED || slot >= 3U) {
        if (slot >= 3U && tray->phase != TRAY_LOCKED) (void)lock(tray, TRAY_RANGE);
        return 0;
    }
    if (tray->pending && tray->target_slot == slot) return 1;
    tray->target_slot = slot;
    tray->target = tray->slot_position[slot];
    tray->pending = 1U;
    if (tray->phase != TRAY_MOVING && tray->phase != TRAY_SETTLING &&
        tray->phase != TRAY_HOLDING)
        tray->phase = TRAY_IDLE;
    tray->fault = TRAY_OK;
    return 1;
}

void vehicle_tray_cancel(VehicleTray *tray)
{
    if (tray->phase == TRAY_LOCKED) return;
    tray->pending = 0U;
    tray->phase = TRAY_IDLE;
    tray->fault = TRAY_OK;
}

static VehicleTrayOutput validate(VehicleTray *tray, uint32_t now,
                                  const VehicleTrayInput *in)
{
    if (in->estop) return lock(tray, TRAY_ESTOP);
    if (!in->permitted) return lock(tray, TRAY_PERMIT);
    if (!in->gripper_safe || !in->axis_safe || !in->chassis_stopped)
        return lock(tray, TRAY_INTERLOCK);
    if (!in->valid) return lock(tray, TRAY_SENSOR);
    if (now - in->sample_ms > TRAY_SAMPLE_MS) return lock(tray, TRAY_STALE);
    return TRAY_HOLD;
}

VehicleTrayOutput vehicle_tray_tick(VehicleTray *tray, uint32_t now,
                                    const VehicleTrayInput *in)
{
    if (tray->phase == TRAY_LOCKED) return TRAY_HOLD;
    if (!tray->pending) return TRAY_HOLD;
    VehicleTrayOutput safe = validate(tray, now, in);
    if (tray->phase == TRAY_LOCKED) return safe;
    if (tray->phase == TRAY_IDLE) {
        tray->phase = TRAY_MOVING;
        tray->started_ms = now;
        tray->progress_ms = in->sample_ms;
        tray->last_position = in->position;
    }
    if (now - tray->started_ms >= TRAY_TIMEOUT_MS)
        return lock(tray, TRAY_TIMEOUT);
    int32_t error = tray->target - in->position;
    int32_t distance = error < 0 ? -error : error;
    if (distance <= tray->tolerance) {
        if (tray->phase != TRAY_SETTLING && tray->phase != TRAY_HOLDING) {
            tray->phase = TRAY_SETTLING;
            tray->settle_ms = in->sample_ms;
        }
        if (tray->phase == TRAY_SETTLING &&
            in->sample_ms - tray->settle_ms >= TRAY_SETTLE_MS)
            tray->phase = TRAY_HOLDING;
        return TRAY_HOLD;
    }
    tray->phase = TRAY_MOVING;
    if (in->position != tray->last_position) {
        tray->last_position = in->position;
        tray->progress_ms = in->sample_ms;
    } else if (in->sample_ms - tray->progress_ms >= TRAY_STALL_MS) {
        return lock(tray, TRAY_STALLED);
    }
    return error < 0 ? TRAY_MOVE_NEGATIVE : TRAY_MOVE_POSITIVE;
}
