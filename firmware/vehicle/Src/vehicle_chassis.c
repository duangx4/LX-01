#include "vehicle_chassis.h"

#include <string.h>

/* STEP dimensions rounded to mm. 79 mm/s at R38 is just under the bench
   limit of 20 rpm. Scale all wheels together to preserve the velocity ratio. */
static const VehicleDriveConfig lx01 = {
    .geometry = {38, 203, 221, 79},
    .zdt = {38, 20, {0, 1, 0, 1}, {1, 3, 2, 4}} /* FL, FR, RL, RR */
};

void vehicle_chassis_init(VehicleChassis *car)
{
    memset(car, 0, sizeof *car);
    vehicle_motion_safety_init(&car->safety, LX01_WATCHDOG_MS);
    car->needs_stop = 1U;
}

void vehicle_chassis_rx_fault(VehicleChassis *car)
{
    bridge_wire_parser_reset(&car->safety.link.parser);
    car->safety.command_valid = 0U;
    car->armed = 0U;
    car->needs_stop = 1U;
}

void vehicle_chassis_estop(VehicleChassis *car)
{
    car->latched_faults |= LX01_FAULT_ESTOP;
    vehicle_chassis_rx_fault(car);
}

static int set_target(VehicleChassis *car)
{
    const BridgeWireMotion *cmd = vehicle_motion_safety_command(&car->safety);
    VehicleWheelCommand wheels;
    VehicleZdtWheelCommand motors[4];
    if (!vehicle_drive_mix(cmd->vx_mm_s, cmd->vy_mm_s, cmd->wz_mrad_s, &lx01.geometry, &wheels) ||
        !vehicle_zdt_from_wheels(&wheels, &lx01.zdt, motors)) return 0;
    for (unsigned int i = 0; i < 4U; ++i)
        car->target_rpm[i] = motors[i].direction ? -(int32_t)motors[i].rpm : motors[i].rpm;
    return 1;
}

static int at_rest(const VehicleChassis *car)
{
    return !(car->target_rpm[0] || car->target_rpm[1] || car->target_rpm[2] || car->target_rpm[3]);
}

static int partial_expired(const VehicleChassis *car, uint32_t now_ms)
{
    /* A 22-byte velocity takes under 2 ms at 115200 8N1. Do not wait a full
       command watchdog for a truncated STOP. Use the first byte's ISR time. */
    return car->safety.link.parser.used && now_ms - car->frame_started_ms > LX01_OUTPUT_MS;
}

void vehicle_chassis_feed(VehicleChassis *car, uint8_t byte, uint32_t received_ms)
{
    if (car->latched_faults) return;
    BridgeRx *link = &car->safety.link;
    /* A delayed suffix must not make a pre-disconnect motion look fresh. */
    if ((car->armed && received_ms - link->last_arrival_ms > LX01_WATCHDOG_MS) ||
        partial_expired(car, received_ms))
        vehicle_chassis_rx_fault(car);
    if (!link->parser.used) {
        if (car->armed && byte != BRIDGE_WIRE_MAGIC) {
            vehicle_chassis_rx_fault(car);
            return;
        }
        car->frame_started_ms = received_ms;
    }
    uint32_t expected = link->last_sequence + 1U;
    int result = vehicle_motion_safety_feed(&car->safety, byte, received_ms);
    /* The shared codec permits opaque payloads. This image accepts exactly
       two schemas; reject a corrupt length before waiting for more bytes. */
    if (result == 0 && link->parser.used == BRIDGE_WIRE_HEADER_SIZE) {
        uint8_t type = link->parser.bytes[2];
        if (!((type == BRIDGE_WIRE_STOP && byte == 0U) ||
              (type == BRIDGE_WIRE_MOTION && byte == 6U)))
            vehicle_chassis_rx_fault(car);
    }
    if (result == 0) return;
    if (result < 0 || (!car->safety.explicit_stop && (!car->armed || link->last_sequence != expected)) ||
        !set_target(car)) {
        vehicle_chassis_rx_fault(car);
        return;
    }
    if (car->safety.explicit_stop) car->armed = 1U;
    if (at_rest(car)) car->needs_stop = 1U;
}

static int send_stops(VehicleCanSend send)
{
    int ok = 1;
    for (unsigned int i = 0; i < 4U; ++i) {
        VehicleZdtCanFrame stop;
        vehicle_zdt_stop_frame(lx01.zdt.node[i], &stop);
        if (!send(&stop)) ok = 0;
    }
    return ok;
}

/* Signed motor RPM in Q8. Share the largest delta across all four wheels;
   one output advances at most 1 RPM, even after a delayed main loop. */
static int ramp_frames(VehicleChassis *car, VehicleZdtCanFrame frames[4],
                       const WheelPoll *poll, uint32_t now_ms)
{
    const int32_t unit = 256;
    int32_t delta[4], largest = unit;
    for (unsigned int i = 0; i < 4U; ++i) {
        delta[i] = car->target_rpm[i] * unit - car->ramp_q8[i];
        int32_t distance = delta[i] < 0 ? -delta[i] : delta[i];
        if (distance > largest) largest = distance;
    }
    for (unsigned int i = 0; i < 4U; ++i) {
        /* The ramp always crosses integer zero before reversing. Start a
           new observation window only when leaving a stopped wheel. */
        if (car->ramp_q8[i] / unit == 0) {
            car->progress_count[i] = poll->report_count[i];
            car->progress_ms[i] = now_ms;
        }
        car->ramp_q8[i] += delta[i] * unit / largest;
        int32_t rpm = car->ramp_q8[i] / unit;
        uint8_t node = lx01.zdt.node[i];
        if (rpm == 0) {
            if (!vehicle_zdt_stop_frame(node, &frames[i])) return 0;
        } else if (!vehicle_zdt_speed_frame(node, (uint8_t)(rpm < 0),
                                           (uint16_t)(rpm < 0 ? -rpm : rpm), &frames[i])) return 0;
    }
    return 1;
}

static void check_progress(VehicleChassis *car, const WheelPoll *poll, uint32_t now_ms)
{
    if (car->checked_sequence == poll->sequence) return;
    car->checked_sequence = poll->sequence;
    for (unsigned int i = 0; i < 4U; ++i) {
        /* Check the last issued motor RPM, not a body target or a fractional
           ramp value. A stationary diagonal wheel must not trip the latch. */
        int32_t rpm = car->ramp_q8[i] / 256;
        if (rpm == 0) continue;
        int64_t delta = poll->report_count[i] - car->progress_count[i];
        if ((rpm < 0 ? -delta : delta) >= LX01_PROGRESS_COUNTS) {
            car->progress_count[i] = poll->report_count[i];
            car->progress_ms[i] = now_ms;
        } else if (now_ms - car->progress_ms[i] >= LX01_PROGRESS_MS) {
            car->latched_faults |= (uint8_t)(1U << i);
        }
    }
    if (car->latched_faults) vehicle_chassis_rx_fault(car);
}

int vehicle_chassis_tick(VehicleChassis *car, uint32_t now_ms, const WheelPoll *poll,
                         VehicleCanSend send)
{
    int fresh = vehicle_motion_safety_tick(&car->safety, now_ms);
    if (partial_expired(car, now_ms) || (car->armed && (!fresh || !wheel_poll_ready(poll, now_ms))))
        vehicle_chassis_rx_fault(car);
    if (car->armed && car->moving) check_progress(car, poll, now_ms);
    if (car->needs_stop) {
        memset(car->ramp_q8, 0, sizeof car->ramp_q8);
        car->moving = 0U;
        car->needs_stop = !send_stops(send);
        if (car->needs_stop) vehicle_chassis_rx_fault(car);
        return !car->needs_stop;
    }
    if (!fresh || !car->armed || at_rest(car) ||
        (car->moving && now_ms - car->last_output_ms < LX01_OUTPUT_MS))
        return 1;

    VehicleZdtCanFrame frames[4];
    if (ramp_frames(car, frames, poll, now_ms)) {
        for (unsigned int i = 0; i < 4U; ++i) {
            if (!send(&frames[i])) break;
            if (i == 3U) {
                car->last_output_ms = now_ms;
                car->moving = 1U;
                return 1;
            }
        }
    }
    vehicle_chassis_rx_fault(car);
    memset(car->ramp_q8, 0, sizeof car->ramp_q8);
    car->moving = 0U;
    car->needs_stop = !send_stops(send);
    return 0;
}
