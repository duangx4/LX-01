#include "vehicle_gripper.h"
#include "vehicle_tray.h"
#include <assert.h>
#include <string.h>

static VehicleGripper gripper;
static VehicleGripperInput gi;
static VehicleTray tray;
static VehicleTrayInput ti;
static uint32_t now;

static void init_gripper(int32_t position)
{
    vehicle_gripper_init(&gripper, 0, 100, 1);
    now = 0;
    gi = (VehicleGripperInput){.sample_ms = 0, .position = position, .valid = 1,
                               .permitted = 1, .tray_safe = 1};
}

static VehicleGripperOutput gtick(uint32_t dt)
{
    now += dt;
    gi.sample_ms += dt;
    return vehicle_gripper_tick(&gripper, now, &gi);
}

static void gripper_locked(VehicleGripperFault fault)
{
    assert(gripper.phase == GRIPPER_LOCKED && gripper.fault == fault);
    assert(gtick(1) == GRIPPER_HOLD);
}

static void drive_gripper(VehicleGripperTarget target, int require_object, int object)
{
    assert(vehicle_gripper_request(&gripper, target, require_object));
    VehicleGripperOutput output = gtick(0);
    for (int i = 0; i < 80 && gripper.phase != GRIPPER_HOLDING; ++i) {
        if (output == GRIPPER_DRIVE_OPEN) gi.position -= 5;
        else if (output == GRIPPER_DRIVE_CLOSE) gi.position += 5;
        gi.object_confirmed = (uint8_t)object;
        output = gtick(10);
    }
    assert(gripper.phase == GRIPPER_HOLDING && output == GRIPPER_HOLD);
}

static void gripper_cycle(void)
{
    init_gripper(0);
    drive_gripper(GRIPPER_CLOSE, 0, 0);
    vehicle_gripper_cancel(&gripper);
    assert(gripper.phase == GRIPPER_IDLE && gtick(10) == GRIPPER_HOLD);
    drive_gripper(GRIPPER_OPEN, 0, 0);
}

static void gripper_confirmation(void)
{
    init_gripper(0);
    assert(vehicle_gripper_request(&gripper, GRIPPER_CLOSE, 1));
    VehicleGripperOutput output = gtick(0);
    for (int i = 0; i < 25 && gripper.phase != GRIPPER_LOCKED; ++i) {
        if (output == GRIPPER_DRIVE_CLOSE) gi.position += 5;
        output = gtick(10);
    }
    gripper_locked(GRIPPER_GRASP_MISSING);
    init_gripper(0);
    drive_gripper(GRIPPER_CLOSE, 1, 1);
}

static void gripper_faults(void)
{
    init_gripper(0);
    gi.tray_safe = 0;
    assert(vehicle_gripper_request(&gripper, GRIPPER_CLOSE, 0));
    assert(gtick(0) == GRIPPER_HOLD);
    gripper_locked(GRIPPER_INTERLOCK);
    init_gripper(0);
    gi.valid = 0;
    assert(vehicle_gripper_request(&gripper, GRIPPER_CLOSE, 0));
    assert(gtick(0) == GRIPPER_HOLD);
    gripper_locked(GRIPPER_SENSOR);
    init_gripper(0);
    assert(vehicle_gripper_request(&gripper, GRIPPER_CLOSE, 0));
    gi.sample_ms = 0;
    assert(vehicle_gripper_tick(&gripper, 31, &gi) == GRIPPER_HOLD);
    gripper_locked(GRIPPER_STALE);
    init_gripper(0);
    assert(vehicle_gripper_request(&gripper, GRIPPER_CLOSE, 0));
    assert(gtick(0) == GRIPPER_DRIVE_CLOSE);
    for (int i = 0; i < 14; ++i) assert(gtick(10) == GRIPPER_DRIVE_CLOSE);
    assert(gtick(10) == GRIPPER_HOLD);
    gripper_locked(GRIPPER_STALLED);
}

static void gripper_timeout(void)
{
    init_gripper(0);
    assert(vehicle_gripper_request(&gripper, GRIPPER_CLOSE, 0));
    assert(gtick(0) == GRIPPER_DRIVE_CLOSE);
    for (int i = 0; i < 260; ++i) {
        if (i % 10 == 0) gi.position += 1;
        assert(vehicle_gripper_request(&gripper, GRIPPER_CLOSE, 0));
        VehicleGripperOutput output = gtick(10);
        if (gripper.phase == GRIPPER_LOCKED) break;
        assert(output == GRIPPER_DRIVE_CLOSE || output == GRIPPER_HOLD);
    }
    gripper_locked(GRIPPER_TIMEOUT);
}

static void init_tray(int32_t position)
{
    const int32_t slots[3] = {0, 100, 200};
    vehicle_tray_init(&tray, slots, 1);
    now = 0;
    ti = (VehicleTrayInput){.sample_ms = 0, .position = position, .valid = 1,
                            .permitted = 1, .gripper_safe = 1,
                            .axis_safe = 1, .chassis_stopped = 1};
}

static VehicleTrayOutput ttick(uint32_t dt)
{
    now += dt;
    ti.sample_ms += dt;
    return vehicle_tray_tick(&tray, now, &ti);
}

static void tray_locked(VehicleTrayFault fault)
{
    assert(tray.phase == TRAY_LOCKED && tray.fault == fault);
    assert(ttick(1) == TRAY_HOLD);
}

static void drive_tray(uint8_t slot)
{
    int32_t target = (int32_t)slot * 100;
    assert(vehicle_tray_request(&tray, slot));
    VehicleTrayOutput output = ttick(0);
    for (int i = 0; i < 80 && tray.phase != TRAY_HOLDING; ++i) {
        if (output == TRAY_MOVE_POSITIVE) ti.position += 10;
        else if (output == TRAY_MOVE_NEGATIVE) ti.position -= 10;
        output = ttick(10);
    }
    assert(tray.phase == TRAY_HOLDING && output == TRAY_HOLD);
    assert(ti.position >= target - 1 && ti.position <= target + 1);
}

static void tray_cycle(void)
{
    init_tray(0);
    drive_tray(2);
    vehicle_tray_cancel(&tray);
    assert(tray.phase == TRAY_IDLE && ttick(10) == TRAY_HOLD);
    drive_tray(1);
    drive_tray(0);
}

static void tray_interlocks(void)
{
    init_tray(0);
    assert(!vehicle_tray_request(&tray, 3));
    tray_locked(TRAY_RANGE);
    init_tray(0);
    ti.gripper_safe = 0;
    assert(vehicle_tray_request(&tray, 1));
    assert(ttick(0) == TRAY_HOLD);
    tray_locked(TRAY_INTERLOCK);
    init_tray(0);
    ti.axis_safe = 0;
    assert(vehicle_tray_request(&tray, 1));
    assert(ttick(0) == TRAY_HOLD);
    tray_locked(TRAY_INTERLOCK);
    init_tray(0);
    ti.chassis_stopped = 0;
    assert(vehicle_tray_request(&tray, 1));
    assert(ttick(0) == TRAY_HOLD);
    tray_locked(TRAY_INTERLOCK);
    init_tray(0);
    ti.estop = 1;
    assert(vehicle_tray_request(&tray, 1));
    assert(ttick(0) == TRAY_HOLD);
    tray_locked(TRAY_ESTOP);
}

static void tray_feedback(void)
{
    init_tray(0);
    assert(vehicle_tray_request(&tray, 2));
    ti.sample_ms = 0;
    assert(vehicle_tray_tick(&tray, 31, &ti) == TRAY_HOLD);
    tray_locked(TRAY_STALE);
    init_tray(0);
    assert(vehicle_tray_request(&tray, 2));
    assert(ttick(0) == TRAY_MOVE_POSITIVE);
    for (int i = 0; i < 14; ++i) assert(ttick(10) == TRAY_MOVE_POSITIVE);
    assert(ttick(10) == TRAY_HOLD);
    tray_locked(TRAY_STALLED);
}

static void tray_timeout(void)
{
    init_tray(0);
    assert(vehicle_tray_request(&tray, 2));
    assert(ttick(0) == TRAY_MOVE_POSITIVE);
    for (int i = 0; i < 260; ++i) {
        if (i % 10 == 0) ti.position += 1;
        assert(vehicle_tray_request(&tray, 2));
        VehicleTrayOutput output = ttick(10);
        if (tray.phase == TRAY_LOCKED) break;
        assert(output == TRAY_MOVE_POSITIVE || output == TRAY_HOLD);
    }
    tray_locked(TRAY_TIMEOUT);
}

int main(int argc, char **argv)
{
    if (argc != 2) return 1;
#define RUN(name) if (!strcmp(argv[1], #name)) { name(); return 0; }
    RUN(gripper_cycle)
    RUN(gripper_confirmation)
    RUN(gripper_faults)
    RUN(gripper_timeout)
    RUN(tray_cycle)
    RUN(tray_interlocks)
    RUN(tray_feedback)
    RUN(tray_timeout)
    return 1;
}
