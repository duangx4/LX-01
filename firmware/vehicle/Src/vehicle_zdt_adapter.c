#include "vehicle_zdt_adapter.h"

#include <stdint.h>

static uint16_t speed_to_rpm(int32_t speed_mm_s, int32_t radius_mm, uint16_t max_rpm)
{
    int64_t magnitude = speed_mm_s < 0 ? -(int64_t)speed_mm_s : speed_mm_s;
    /* rpm = mm/s * 60 / (2*pi*r); 9549 is 60*1000/(2*pi). */
    int64_t rpm = (magnitude * 9549 + (500LL * radius_mm)) / (1000LL * radius_mm);
    if (rpm > max_rpm) rpm = max_rpm;
    return (uint16_t)rpm;
}

int vehicle_zdt_from_wheels(const VehicleWheelCommand *wheels,
                            const VehicleZdtConfig *config,
                            VehicleZdtWheelCommand out[4])
{
    const int32_t speed[4] = {wheels ? wheels->fl_mm_s : 0,
                              wheels ? wheels->fr_mm_s : 0,
                              wheels ? wheels->rl_mm_s : 0,
                              wheels ? wheels->rr_mm_s : 0};
    if (wheels == 0 || config == 0 || out == 0 || config->wheel_radius_mm <= 0 ||
        config->max_rpm == 0U) return 0;
    for (unsigned int i = 0; i < 4U; ++i) {
        out[i].node = config->node[i];
        out[i].direction = config->forward_direction[i] ^ (speed[i] < 0 ? 1U : 0U);
        out[i].rpm = speed_to_rpm(speed[i], config->wheel_radius_mm, config->max_rpm);
    }
    return 1;
}

int vehicle_zdt_adapter_selftest(void)
{
    VehicleWheelCommand wheels = {40, -40, 0, 500};
    VehicleZdtConfig config = {40, 20, {0, 0, 1, 1}, {1, 2, 3, 4}};
    VehicleZdtWheelCommand out[4];
    if (!vehicle_zdt_from_wheels(&wheels, &config, out)) return 0;
    if (out[0].node != 1U || out[0].direction != 0U || out[0].rpm != 10U) return 0;
    if (out[1].node != 2U || out[1].direction != 1U || out[1].rpm != 10U) return 0;
    if (out[2].node != 3U || out[2].direction != 1U || out[2].rpm != 0U) return 0;
    if (out[3].node != 4U || out[3].direction != 1U || out[3].rpm != 20U) return 0;
    return 1;
}
