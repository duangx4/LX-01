#include "vehicle_task_guard.h"
#include <string.h>

#define TASK_SAMPLE_MS 50U
#define TASK_PHASE_TIMEOUT_MS 2500U

static VehicleTaskAction lock(VehicleTaskGuard *guard, VehicleTaskFault fault)
{
    guard->phase = TASK_LOCKED;
    guard->fault = fault;
    guard->pending = 0U;
    return TASK_HOLD;
}

void vehicle_task_guard_init(VehicleTaskGuard *guard)
{
    memset(guard, 0, sizeof *guard);
}

int vehicle_task_guard_request(VehicleTaskGuard *guard, uint8_t slot, int release_required)
{
    if (guard->phase == TASK_LOCKED || slot >= 3U) {
        if (slot >= 3U && guard->phase != TASK_LOCKED) (void)lock(guard, TASK_SLOT);
        return 0;
    }
    if (guard->pending && guard->slot == slot &&
        guard->release_required == (uint8_t)(release_required != 0)) return 1;
    if (guard->pending) {
        (void)lock(guard, TASK_CONFIG);
        return 0;
    }
    guard->slot = slot;
    guard->release_required = (uint8_t)(release_required != 0);
    guard->pending = 1U;
    guard->phase = TASK_WAIT_STOPPED;
    guard->fault = TASK_OK;
    guard->started = 0U;
    guard->phase_started = 0U;
    guard->started_ms = 0U;
    guard->phase_ms = 0U;
    return 1;
}

void vehicle_task_guard_cancel(VehicleTaskGuard *guard)
{
    if (guard->phase == TASK_LOCKED) return;
    guard->pending = 0U;
    guard->phase = TASK_IDLE;
    guard->fault = TASK_OK;
}

static VehicleTaskAction validate(VehicleTaskGuard *guard, uint32_t now,
                                  const VehicleTaskInput *in)
{
    if (!in) return lock(guard, TASK_CONFIG);
    if (in->estop) return lock(guard, TASK_ESTOP);
    if (!in->permitted) return lock(guard, TASK_PERMIT);
    if (!in->valid) return lock(guard, TASK_STALE);
    if (now - in->sample_ms > TASK_SAMPLE_MS) return lock(guard, TASK_STALE);
    return TASK_HOLD;
}

VehicleTaskAction vehicle_task_guard_tick(VehicleTaskGuard *guard, uint32_t now,
                                          const VehicleTaskInput *in)
{
    if (guard->phase == TASK_LOCKED) return TASK_HOLD;
    if (!guard->pending) return guard->phase == TASK_DONE ? TASK_COMPLETE : TASK_HOLD;
    VehicleTaskAction safe = validate(guard, now, in);
    if (guard->phase == TASK_LOCKED) return safe;
    if (!guard->started) {
        guard->started = 1U;
        guard->started_ms = now;
    }
    if (!guard->phase_started) {
        guard->phase_started = 1U;
        guard->phase_ms = now;
    }
    if (now - guard->phase_ms >= TASK_PHASE_TIMEOUT_MS)
        return lock(guard, TASK_TIMEOUT);

    switch (guard->phase) {
    case TASK_WAIT_STOPPED:
        if (!in->chassis_stopped) return TASK_WAIT_FOR_STOP;
        guard->phase = TASK_WAIT_AXES;
        guard->phase_ms = now;
        return TASK_WAIT_FOR_AXES;
    case TASK_WAIT_AXES:
        if (!in->chassis_stopped) return lock(guard, TASK_UNSTABLE);
        if (!in->axes_ready) return TASK_WAIT_FOR_AXES;
        guard->phase = TASK_WAIT_GRIPPER;
        guard->phase_ms = now;
        return TASK_WAIT_FOR_GRIPPER;
    case TASK_WAIT_GRIPPER:
        if (!in->chassis_stopped || !in->axes_ready) return lock(guard, TASK_UNSTABLE);
        if (!in->gripper_confirmed) return TASK_WAIT_FOR_GRIPPER;
        guard->phase = TASK_SELECT_TRAY;
        guard->phase_ms = now;
        return TASK_SELECT_SLOT;
    case TASK_SELECT_TRAY:
        if (!in->chassis_stopped || !in->axes_ready || !in->gripper_confirmed)
            return lock(guard, TASK_UNSTABLE);
        if (!in->tray_at_slot) return TASK_SELECT_SLOT;
        if (!guard->release_required) {
            guard->phase = TASK_DONE;
            guard->pending = 0U;
            return TASK_COMPLETE;
        }
        guard->phase = TASK_RELEASE;
        guard->phase_ms = now;
        return TASK_RELEASE_GRIPPER;
    case TASK_RELEASE:
        if (!in->chassis_stopped || !in->axes_ready || !in->tray_at_slot)
            return lock(guard, TASK_UNSTABLE);
        if (!in->release_confirmed) return TASK_RELEASE_GRIPPER;
        guard->phase = TASK_DONE;
        guard->pending = 0U;
        return TASK_COMPLETE;
    default:
        return TASK_HOLD;
    }
}
