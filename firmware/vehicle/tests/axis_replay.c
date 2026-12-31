#include "vehicle_axis.h"
#include <assert.h>
#include <limits.h>
#include <string.h>

static VehicleAxis axis;
static VehicleAxisInput in;
static uint32_t now;

static void init_axis(VehicleAxisKind kind, int32_t position)
{
    vehicle_axis_init(&axis, kind, 100, 1);
    now = 0;
    in = (VehicleAxisInput){.sample_ms = 0, .position = position, .valid = 1,
                            .homed = 1, .permitted = 1,
                            .support_confirmed = (uint8_t)(kind == AXIS_LIFT)};
}

static VehicleAxisOutput tick(uint32_t dt)
{
    now += dt;
    in.sample_ms += dt;
    return vehicle_axis_tick(&axis, now, &in);
}

static void assert_locked(VehicleAxisFault fault)
{
    assert(axis.phase == AXIS_LOCKED && axis.fault == fault);
    assert(tick(1) == AXIS_HOLD);
}

static void run_to(int32_t target)
{
    assert(vehicle_axis_request(&axis, target));
    VehicleAxisOutput output = tick(0);
    for (int i = 0; i < 80 && axis.phase != AXIS_HOLDING; ++i) {
        if (output == AXIS_MOVE_POSITIVE) in.position += 5;
        else if (output == AXIS_MOVE_NEGATIVE) in.position -= 5;
        output = tick(10);
    }
    assert(axis.phase == AXIS_HOLDING && output == AXIS_HOLD);
    assert(in.position >= target - 1 && in.position <= target + 1);
    assert(tick(10) == AXIS_HOLD);
}

static void normal_motion(void)
{
    init_axis(AXIS_SLIDE, 10);
    run_to(50);
    assert(axis.target == 50);
    vehicle_axis_cancel(&axis);
    assert(axis.phase == AXIS_IDLE && tick(10) == AXIS_HOLD);
    assert(vehicle_axis_request(&axis, 20));
    run_to(20);
    init_axis(AXIS_LIFT, 90);
    run_to(40);
}

static void invalid_inputs(void)
{
    init_axis(AXIS_SLIDE, 10);
    assert(!vehicle_axis_request(&axis, -1));
    assert_locked(AXIS_RANGE);
    init_axis(AXIS_SLIDE, 10);
    assert(!vehicle_axis_request(&axis, 101));
    assert_locked(AXIS_RANGE);
    init_axis(AXIS_SLIDE, 10);
    in.homed = 0;
    assert(vehicle_axis_request(&axis, 20));
    assert(tick(0) == AXIS_HOLD);
    assert_locked(AXIS_NOT_HOMED);
    init_axis(AXIS_LIFT, 10);
    in.support_confirmed = 0;
    assert(vehicle_axis_request(&axis, 20));
    assert(tick(0) == AXIS_HOLD);
    assert_locked(AXIS_SUPPORT);
    init_axis(AXIS_SLIDE, 10);
    in.permitted = 0;
    assert(vehicle_axis_request(&axis, 20));
    assert(tick(0) == AXIS_HOLD);
    assert_locked(AXIS_PERMIT);
    init_axis(AXIS_SLIDE, 10);
    in.estop = 1;
    assert(vehicle_axis_request(&axis, 20));
    assert(tick(0) == AXIS_HOLD);
    assert_locked(AXIS_ESTOP);
}

static void feedback_and_limits(void)
{
    init_axis(AXIS_SLIDE, 10);
    assert(vehicle_axis_request(&axis, 40));
    in.sample_ms = 0;
    assert(vehicle_axis_tick(&axis, 31, &in) == AXIS_HOLD);
    assert_locked(AXIS_STALE);
    init_axis(AXIS_SLIDE, 10);
    in.near_limit = in.far_limit = 1;
    assert(vehicle_axis_request(&axis, 40));
    assert(tick(0) == AXIS_HOLD);
    assert_locked(AXIS_SENSOR);
    init_axis(AXIS_SLIDE, 10);
    in.near_limit = 1;
    assert(vehicle_axis_request(&axis, 0));
    assert(tick(0) == AXIS_HOLD);
    assert_locked(AXIS_LIMIT);
    init_axis(AXIS_SLIDE, 10);
    in.position = -1;
    assert(vehicle_axis_request(&axis, 20));
    assert(tick(0) == AXIS_HOLD);
    assert_locked(AXIS_TRAVEL);
    init_axis(AXIS_SLIDE, 10);
    in.far_limit = 1;
    in.position = 90;
    assert(vehicle_axis_request(&axis, 100));
    assert(tick(0) == AXIS_HOLD);
    assert_locked(AXIS_LIMIT);
}

static void drift_and_cancel(void)
{
    init_axis(AXIS_SLIDE, 10);
    run_to(50);
    in.position = 54;
    assert(tick(10) == AXIS_MOVE_NEGATIVE);
    in.position = 50;
    assert(tick(10) == AXIS_HOLD);
    vehicle_axis_cancel(&axis);
    in.position = 30;
    assert(tick(10) == AXIS_HOLD);
    assert(vehicle_axis_request(&axis, 40));
    assert(tick(0) == AXIS_MOVE_POSITIVE);
}

static void repeated_request_timeout(void)
{
    init_axis(AXIS_SLIDE, 0);
    assert(vehicle_axis_request(&axis, 80));
    assert(tick(0) == AXIS_MOVE_POSITIVE);
    for (int i = 0; i < 410; ++i) {
        if (i % 10 == 0) in.position += 1;
        assert(vehicle_axis_request(&axis, 80));
        VehicleAxisOutput output = tick(10);
        if (axis.phase == AXIS_LOCKED) break;
        assert(output == AXIS_MOVE_POSITIVE || output == AXIS_HOLD);
    }
    assert_locked(AXIS_TIMEOUT);
}

static void stalled_and_holding(void)
{
    init_axis(AXIS_SLIDE, 0);
    assert(vehicle_axis_request(&axis, 50));
    assert(tick(0) == AXIS_MOVE_POSITIVE);
    for (int i = 0; i < 14; ++i) assert(tick(10) == AXIS_MOVE_POSITIVE);
    assert(tick(10) == AXIS_HOLD);
    assert_locked(AXIS_STALLED);
    init_axis(AXIS_SLIDE, 50);
    assert(vehicle_axis_request(&axis, 50));
    assert(tick(0) == AXIS_HOLD);
    for (int i = 0; i < 2; ++i) assert(tick(10) == AXIS_HOLD);
    assert(axis.phase == AXIS_HOLDING);
}

int main(int argc, char **argv)
{
    if (argc != 2) return 1;
#define RUN(name) if (!strcmp(argv[1], #name)) { name(); return 0; }
    RUN(normal_motion)
    RUN(invalid_inputs)
    RUN(feedback_and_limits)
    RUN(drift_and_cancel)
    RUN(repeated_request_timeout)
    RUN(stalled_and_holding)
    return 1;
}
