#include "vehicle_task_guard.h"
#include <assert.h>
#include <string.h>

static VehicleTaskGuard guard;
static VehicleTaskInput in;
static uint32_t now;

static void init(void)
{
    vehicle_task_guard_init(&guard);
    now = 0;
    in = (VehicleTaskInput){.sample_ms = 0, .valid = 1, .permitted = 1};
}

static VehicleTaskAction tick(uint32_t dt)
{
    now += dt;
    in.sample_ms += dt;
    return vehicle_task_guard_tick(&guard, now, &in);
}

static void locked(VehicleTaskFault fault)
{
    assert(guard.phase == TASK_LOCKED && guard.fault == fault);
    assert(tick(1) == TASK_HOLD);
}

static void normal_release(void)
{
    init();
    assert(vehicle_task_guard_request(&guard, 2, 1));
    assert(tick(0) == TASK_WAIT_FOR_STOP);
    in.chassis_stopped = 1;
    assert(tick(10) == TASK_WAIT_FOR_AXES);
    in.axes_ready = 1;
    assert(tick(10) == TASK_WAIT_FOR_GRIPPER);
    in.gripper_confirmed = 1;
    assert(tick(10) == TASK_SELECT_SLOT);
    assert(tick(10) == TASK_SELECT_SLOT);
    in.tray_at_slot = 1;
    assert(tick(10) == TASK_RELEASE_GRIPPER);
    assert(tick(10) == TASK_RELEASE_GRIPPER);
    in.release_confirmed = 1;
    assert(tick(10) == TASK_COMPLETE && guard.phase == TASK_DONE);
    assert(tick(10) == TASK_COMPLETE);
}

static void no_release_and_cancel(void)
{
    init();
    in.chassis_stopped = in.axes_ready = in.gripper_confirmed = in.tray_at_slot = 1;
    assert(vehicle_task_guard_request(&guard, 0, 0));
    assert(tick(0) == TASK_WAIT_FOR_AXES);
    assert(tick(10) == TASK_WAIT_FOR_GRIPPER);
    assert(tick(10) == TASK_SELECT_SLOT);
    assert(tick(10) == TASK_COMPLETE && guard.phase == TASK_DONE);
    vehicle_task_guard_cancel(&guard);
    assert(guard.phase == TASK_IDLE && tick(10) == TASK_HOLD);
    assert(vehicle_task_guard_request(&guard, 1, 0));
}

static void ordering_faults(void)
{
    init();
    in.chassis_stopped = in.axes_ready = in.gripper_confirmed = 1;
    assert(vehicle_task_guard_request(&guard, 0, 1));
    assert(tick(0) == TASK_WAIT_FOR_AXES);
    in.tray_at_slot = 1;
    assert(tick(10) == TASK_WAIT_FOR_GRIPPER);
    assert(tick(10) == TASK_SELECT_SLOT);
    in.axes_ready = 0;
    assert(tick(10) == TASK_HOLD);
    locked(TASK_UNSTABLE);
    init();
    in.chassis_stopped = in.axes_ready = in.gripper_confirmed = in.tray_at_slot = 1;
    assert(vehicle_task_guard_request(&guard, 0, 1));
    assert(tick(0) == TASK_WAIT_FOR_AXES);
    assert(tick(10) == TASK_WAIT_FOR_GRIPPER);
    assert(tick(10) == TASK_SELECT_SLOT);
    in.tray_at_slot = 1;
    assert(tick(10) == TASK_RELEASE_GRIPPER);
    in.tray_at_slot = 0;
    assert(tick(10) == TASK_HOLD);
    locked(TASK_UNSTABLE);
}

static void stale_estop_and_slot(void)
{
    init();
    assert(!vehicle_task_guard_request(&guard, 3, 0));
    locked(TASK_SLOT);
    init();
    assert(vehicle_task_guard_request(&guard, 0, 0));
    assert(vehicle_task_guard_tick(&guard, 51, &in) == TASK_HOLD);
    locked(TASK_STALE);
    init();
    in.estop = 1;
    assert(vehicle_task_guard_request(&guard, 0, 0));
    assert(tick(0) == TASK_HOLD);
    locked(TASK_ESTOP);
}

static void repeated_request_timeout(void)
{
    init();
    assert(vehicle_task_guard_request(&guard, 1, 0));
    for (int i = 0; i < 260; ++i) {
        assert(vehicle_task_guard_request(&guard, 1, 0));
        VehicleTaskAction action = tick(10);
        if (guard.phase == TASK_LOCKED) break;
        assert(action == TASK_WAIT_FOR_STOP);
    }
    locked(TASK_TIMEOUT);
}

static void zero_timestamp_timeout(void)
{
    init();
    assert(vehicle_task_guard_request(&guard, 0, 0));
    assert(tick(0) == TASK_WAIT_FOR_STOP);
    assert(tick(2500) == TASK_HOLD);
    locked(TASK_TIMEOUT);
}

static void conflicting_request_locks(void)
{
    init();
    assert(vehicle_task_guard_request(&guard, 0, 0));
    assert(tick(0) == TASK_WAIT_FOR_STOP);
    assert(!vehicle_task_guard_request(&guard, 1, 0));
    locked(TASK_CONFIG);
    vehicle_task_guard_cancel(&guard);
    assert(guard.phase == TASK_LOCKED && guard.fault == TASK_CONFIG);
    init();
    assert(vehicle_task_guard_request(&guard, 1, 0));
}

static void null_input_locks(void)
{
    init();
    assert(vehicle_task_guard_request(&guard, 0, 0));
    assert(vehicle_task_guard_tick(&guard, 0, 0) == TASK_HOLD);
    locked(TASK_CONFIG);
}

static void phase_request_is_idempotent(void)
{
    init();
    assert(vehicle_task_guard_request(&guard, 0, 0));
    assert(tick(0) == TASK_WAIT_FOR_STOP);
    in.chassis_stopped = 1;
    assert(tick(10) == TASK_WAIT_FOR_AXES);
    assert(vehicle_task_guard_request(&guard, 0, 0));
    assert(tick(2500) == TASK_HOLD);
    locked(TASK_TIMEOUT);
}

static void cancel_lock(void)
{
    init();
    in.permitted = 0;
    assert(vehicle_task_guard_request(&guard, 0, 0));
    assert(tick(0) == TASK_HOLD);
    vehicle_task_guard_cancel(&guard);
    assert(guard.phase == TASK_LOCKED && guard.fault == TASK_PERMIT);
}

int main(int argc, char **argv)
{
    if (argc != 2) return 1;
#define RUN(name) if (!strcmp(argv[1], #name)) { name(); return 0; }
    RUN(normal_release)
    RUN(no_release_and_cancel)
    RUN(ordering_faults)
    RUN(stale_estop_and_slot)
    RUN(repeated_request_timeout)
    RUN(zero_timestamp_timeout)
    RUN(conflicting_request_locks)
    RUN(null_input_locks)
    RUN(phase_request_is_idempotent)
    RUN(cancel_lock)
    return 1;
}
