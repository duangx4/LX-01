#include "vehicle_motion_safety.h"

#include <string.h>

static void clear_command(VehicleMotionSafety *state)
{
    state->command = (BridgeWireMotion){0, 0, 0};
    state->command_valid = 0U;
    state->explicit_stop = 0U;
}

void vehicle_motion_safety_init(VehicleMotionSafety *state, uint32_t watchdog_ms)
{
    if (state == 0) return;
    memset(state, 0, sizeof *state);
    bridge_rx_init(&state->link, watchdog_ms);
    clear_command(state);
}

int vehicle_motion_safety_feed(VehicleMotionSafety *state, uint8_t byte,
                               uint32_t arrival_ms)
{
    BridgeWireFrame frame;
    BridgeWireMotion motion;
    int status;
    if (state == 0) return -1;
    status = bridge_rx_feed(&state->link, byte, arrival_ms, &frame);
    if (status <= 0) {
        if (status < 0) {
            ++state->fault_count;
            clear_command(state);
        }
        return status;
    }
    if (frame.type == BRIDGE_WIRE_STOP) {
        if (frame.length != 0U) {
            ++state->fault_count;
            clear_command(state);
            return -1;
        }
        clear_command(state);
        state->command_valid = 1U;
        state->explicit_stop = 1U;
        return 1;
    }
    if (frame.type != BRIDGE_WIRE_MOTION || !bridge_wire_decode_motion(&frame, &motion)) {
        ++state->fault_count;
        clear_command(state);
        return -1;
    }
    state->command = motion;
    state->explicit_stop = 0U;
    state->command_valid = 1U;
    return 1;
}

int vehicle_motion_safety_tick(VehicleMotionSafety *state, uint32_t now_ms)
{
    if (state == 0 || !bridge_rx_tick(&state->link, now_ms)) {
        if (state != 0) clear_command(state);
        return 0;
    }
    return state->command_valid != 0U;
}

const BridgeWireMotion *vehicle_motion_safety_command(const VehicleMotionSafety *state)
{
    static const BridgeWireMotion zero = {0, 0, 0};
    if (state == 0 || state->command_valid == 0U) return &zero;
    return &state->command;
}

int vehicle_motion_safety_selftest(void)
{
    VehicleMotionSafety state;
    uint8_t wire[22] = {
        0xA5, 1, BRIDGE_WIRE_MOTION, 1, 0, 0, 0, 0x10, 0, 0, 0, 6,
        0xF4, 0x01, 0x00, 0x00, 0xDC, 0x05, 0, 0, 0, 0
    };
    uint32_t crc = bridge_wire_crc32(wire, 18);
    wire[18] = (uint8_t)crc; wire[19] = (uint8_t)(crc >> 8);
    wire[20] = (uint8_t)(crc >> 16); wire[21] = (uint8_t)(crc >> 24);
    vehicle_motion_safety_init(&state, 160U);
    for (unsigned int i = 0; i < sizeof wire; ++i)
        if (vehicle_motion_safety_feed(&state, wire[i], 100U) == 1) {
            const BridgeWireMotion *command = vehicle_motion_safety_command(&state);
            if (command->vx_mm_s != 500 || command->wz_mrad_s != 1500 ||
                !vehicle_motion_safety_tick(&state, 259U) ||
                vehicle_motion_safety_tick(&state, 261U) ||
                vehicle_motion_safety_command(&state)->vx_mm_s != 0) return 0;
            return 1;
        }
    return 0;
}
