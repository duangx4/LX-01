#ifndef VEHICLE_TASK_GUARD_H
#define VEHICLE_TASK_GUARD_H

#include <stdint.h>

typedef enum {
    TASK_IDLE, TASK_WAIT_STOPPED, TASK_WAIT_AXES, TASK_WAIT_GRIPPER,
    TASK_SELECT_TRAY, TASK_RELEASE, TASK_DONE, TASK_LOCKED
} VehicleTaskPhase;
typedef enum {
    TASK_HOLD, TASK_WAIT_FOR_STOP, TASK_WAIT_FOR_AXES, TASK_WAIT_FOR_GRIPPER,
    TASK_SELECT_SLOT, TASK_RELEASE_GRIPPER, TASK_COMPLETE
} VehicleTaskAction;
typedef enum {
    TASK_OK, TASK_CONFIG, TASK_PERMIT, TASK_ESTOP, TASK_STALE,
    TASK_TIMEOUT, TASK_UNSTABLE, TASK_SLOT
} VehicleTaskFault;

typedef struct {
    uint32_t sample_ms;
    uint8_t valid, permitted, estop, chassis_stopped, axes_ready;
    uint8_t gripper_confirmed, tray_at_slot, release_confirmed;
} VehicleTaskInput;

typedef struct {
    VehicleTaskPhase phase;
    VehicleTaskFault fault;
    uint8_t slot, release_required, pending;
    uint8_t started, phase_started;
    uint32_t started_ms, phase_ms;
} VehicleTaskGuard;

void vehicle_task_guard_init(VehicleTaskGuard *guard);
int vehicle_task_guard_request(VehicleTaskGuard *guard, uint8_t slot, int release_required);
void vehicle_task_guard_cancel(VehicleTaskGuard *guard);
VehicleTaskAction vehicle_task_guard_tick(VehicleTaskGuard *guard, uint32_t now,
                                          const VehicleTaskInput *in);

#endif
