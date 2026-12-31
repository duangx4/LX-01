#include "vehicle_gripper.h"
#include <string.h>

#define GRIPPER_SAMPLE_MS 30U
#define GRIPPER_SETTLE_MS 20U
#define GRIPPER_STALL_MS 150U
#define GRIPPER_TIMEOUT_MS 2500U

static VehicleGripperOutput lock(VehicleGripper *gripper, VehicleGripperFault fault)
{
    gripper->phase = GRIPPER_LOCKED;
    gripper->fault = fault;
    gripper->pending = 0U;
    return GRIPPER_HOLD;
}

void vehicle_gripper_init(VehicleGripper *gripper, int32_t open_position,
                          int32_t close_position, int32_t tolerance)
{
    memset(gripper, 0, sizeof *gripper);
    gripper->open_position = open_position;
    gripper->close_position = close_position;
    gripper->tolerance = tolerance;
    if (open_position == close_position || tolerance < 0) (void)lock(gripper, GRIPPER_CONFIG);
}

int vehicle_gripper_request(VehicleGripper *gripper, VehicleGripperTarget target,
                            int require_object)
{
    if (gripper->phase == GRIPPER_LOCKED ||
        (target != GRIPPER_OPEN && target != GRIPPER_CLOSE)) return 0;
    int32_t position = target == GRIPPER_OPEN ? gripper->open_position : gripper->close_position;
    if (gripper->pending && gripper->target_kind == target &&
        gripper->require_object == (uint8_t)(require_object != 0)) return 1;
    gripper->target_kind = target;
    gripper->target = position;
    gripper->require_object = (uint8_t)(require_object != 0);
    gripper->pending = 1U;
    if (gripper->phase != GRIPPER_MOVING && gripper->phase != GRIPPER_SETTLING &&
        gripper->phase != GRIPPER_HOLDING)
        gripper->phase = GRIPPER_IDLE;
    gripper->fault = GRIPPER_OK;
    return 1;
}

void vehicle_gripper_cancel(VehicleGripper *gripper)
{
    if (gripper->phase == GRIPPER_LOCKED) return;
    gripper->pending = 0U;
    gripper->phase = GRIPPER_IDLE;
    gripper->fault = GRIPPER_OK;
}

static VehicleGripperOutput validate(VehicleGripper *gripper, uint32_t now,
                                     const VehicleGripperInput *in)
{
    if (in->estop) return lock(gripper, GRIPPER_ESTOP);
    if (!in->permitted) return lock(gripper, GRIPPER_PERMIT);
    if (!in->tray_safe) return lock(gripper, GRIPPER_INTERLOCK);
    if (!in->valid) return lock(gripper, GRIPPER_SENSOR);
    if (now - in->sample_ms > GRIPPER_SAMPLE_MS) return lock(gripper, GRIPPER_STALE);
    return GRIPPER_HOLD;
}

VehicleGripperOutput vehicle_gripper_tick(VehicleGripper *gripper, uint32_t now,
                                          const VehicleGripperInput *in)
{
    if (gripper->phase == GRIPPER_LOCKED) return GRIPPER_HOLD;
    if (!gripper->pending) return GRIPPER_HOLD;
    VehicleGripperOutput safe = validate(gripper, now, in);
    if (gripper->phase == GRIPPER_LOCKED) return safe;
    if (gripper->phase == GRIPPER_IDLE) {
        gripper->phase = GRIPPER_MOVING;
        gripper->started_ms = now;
        gripper->progress_ms = in->sample_ms;
        gripper->last_position = in->position;
    }
    if (now - gripper->started_ms >= GRIPPER_TIMEOUT_MS)
        return lock(gripper, GRIPPER_TIMEOUT);
    int32_t error = gripper->target - in->position;
    int32_t distance = error < 0 ? -error : error;
    if (distance <= gripper->tolerance) {
        if (gripper->phase != GRIPPER_SETTLING && gripper->phase != GRIPPER_HOLDING) {
            gripper->phase = GRIPPER_SETTLING;
            gripper->settle_ms = in->sample_ms;
        }
        if (gripper->phase == GRIPPER_SETTLING &&
            in->sample_ms - gripper->settle_ms >= GRIPPER_SETTLE_MS) {
            if (gripper->target_kind == GRIPPER_CLOSE && gripper->require_object &&
                !in->object_confirmed)
                return lock(gripper, GRIPPER_GRASP_MISSING);
            gripper->phase = GRIPPER_HOLDING;
        }
        return GRIPPER_HOLD;
    }
    gripper->phase = GRIPPER_MOVING;
    if (in->position != gripper->last_position) {
        gripper->last_position = in->position;
        gripper->progress_ms = in->sample_ms;
    } else if (in->sample_ms - gripper->progress_ms >= GRIPPER_STALL_MS) {
        return lock(gripper, GRIPPER_STALLED);
    }
    return error > 0 ? GRIPPER_DRIVE_CLOSE : GRIPPER_DRIVE_OPEN;
}
