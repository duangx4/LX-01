#include "vehicle_drive_pipeline.h"

/* The mixer and adapter use FL, FR, RL, RR; physical node 2 is RL. */
const VehicleDriveConfig vehicle_bench_drive_config = {
    {40, 200, 180, 1000},
    {40, 20, {0, 1, 0, 1}, {1, 3, 2, 4}}
};

static int stop_all(const VehicleZdtConfig *config, VehicleZdtCanFrame out[4])
{
    if (config == 0 || out == 0) return 0;
    for (unsigned int i = 0; i < 4U; ++i)
        if (!vehicle_zdt_stop_frame(config->node[i], &out[i])) return 0;
    return 1;
}

int vehicle_drive_pipeline_update(VehicleMotionSafety *safety, uint32_t now_ms,
                                  const VehicleDriveConfig *config,
                                  VehicleZdtCanFrame out[4])
{
    if (safety == 0 || config == 0 || out == 0) return -1;
    if (!vehicle_motion_safety_tick(safety, now_ms))
        return stop_all(&config->zdt, out) ? 0 : -1;
    if (vehicle_drive_pipeline_build(vehicle_motion_safety_command(safety), config, out)) return 1;
    (void)stop_all(&config->zdt, out);
    return -1;
}

int vehicle_drive_pipeline_build(const BridgeWireMotion *body,
                                 const VehicleDriveConfig *config,
                                 VehicleZdtCanFrame out[4])
{
    VehicleWheelCommand wheels;
    VehicleZdtWheelCommand commands[4];
    if (body == 0 || config == 0 || out == 0 ||
        !vehicle_drive_mix(body->vx_mm_s, body->vy_mm_s, body->wz_mrad_s,
                           &config->geometry, &wheels) ||
        !vehicle_zdt_from_wheels(&wheels, &config->zdt, commands)) return 0;
    for (unsigned int i = 0; i < 4U; ++i) {
        if (commands[i].rpm == 0U) {
            if (!vehicle_zdt_stop_frame(commands[i].node, &out[i])) return 0;
        } else if (!vehicle_zdt_speed_frame(commands[i].node, commands[i].direction,
                                            commands[i].rpm, &out[i])) return 0;
    }
    return 1;
}

int vehicle_drive_pipeline_selftest(void)
{
    VehicleMotionSafety safety;
    VehicleDriveConfig config = vehicle_bench_drive_config;
    const uint32_t ids[4] = {0x100U, 0x300U, 0x200U, 0x400U};
    const uint8_t forward[4] = {0U, 1U, 0U, 1U};
    const BridgeWireMotion rotate = {0, 0, 100};
    VehicleZdtCanFrame frames[4];
    uint8_t wire[22] = {
        0xA5, 1, BRIDGE_WIRE_MOTION, 1, 0, 0, 0, 0x10, 0, 0, 0, 6,
        0x28, 0, 0, 0, 0, 0, 0, 0, 0, 0
    };
    uint32_t crc = bridge_wire_crc32(wire, 18);
    wire[18] = (uint8_t)crc; wire[19] = (uint8_t)(crc >> 8);
    wire[20] = (uint8_t)(crc >> 16); wire[21] = (uint8_t)(crc >> 24);
    /* Pipeline idle behavior must produce four stops. */
    vehicle_motion_safety_init(&safety, 160U);
    if (vehicle_drive_pipeline_update(0, 0U, &config, frames) != -1) return 0;
    if (vehicle_drive_pipeline_update(&safety, 0U, &config, frames) != 0 ||
        frames[0].data[0] != 0xFEU || frames[3].data[0] != 0xFEU) return 0;
    /* A legal 40 mm/s forward frame must produce four F6 speed frames. */
    for (unsigned int i = 0; i < sizeof wire; ++i)
        (void)vehicle_motion_safety_feed(&safety, wire[i], 100U);
    if (vehicle_drive_pipeline_update(&safety, 100U, &config, frames) != 1) return 0;
    for (unsigned int i = 0; i < 4U; ++i)
        if (frames[i].ext_id != ids[i] || frames[i].dlc != 7U ||
            frames[i].data[0] != 0xF6U || frames[i].data[1] != forward[i]) return 0;
    if (!vehicle_drive_pipeline_build(&rotate, &config, frames)) return 0;
    for (unsigned int i = 0; i < 4U; ++i)
        if (frames[i].ext_id != ids[i] || frames[i].dlc != 7U ||
            frames[i].data[0] != 0xF6U || frames[i].data[1] != 1U) return 0;
    config.geometry.wheel_radius_mm = 0;
    if (vehicle_drive_pipeline_update(&safety, 100U, &config, frames) != -1) return 0;
    for (unsigned int i = 0; i < 4U; ++i)
        if (frames[i].ext_id != ids[i] || frames[i].data[0] != 0xFEU) return 0;
    config.zdt.node[2] = 0;
    if (vehicle_drive_pipeline_update(&safety, 100U, &config, frames) != -1) return 0;
    config = vehicle_bench_drive_config;
    /* Stale local arrival must return four stops. */
    return vehicle_drive_pipeline_update(&safety, 261U, &config, frames) == 0 &&
           frames[0].data[0] == 0xFEU && frames[3].data[0] == 0xFEU;
}
