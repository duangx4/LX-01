#include "vehicle_zdt_frame.h"

#include <string.h>

int vehicle_zdt_speed_frame(uint8_t node, uint8_t direction, uint16_t rpm,
                            VehicleZdtCanFrame *out)
{
    if (node == 0U || direction > 1U || rpm == 0U || out == 0) return 0;
    memset(out, 0, sizeof *out);
    out->ext_id = (uint32_t)node << 8;
    out->dlc = 7U;
    out->data[0] = 0xF6U;
    out->data[1] = direction;
    out->data[2] = (uint8_t)(rpm >> 8);
    out->data[3] = (uint8_t)rpm;
    out->data[4] = 10U;
    out->data[5] = 0U;
    out->data[6] = 0x6BU;
    return 1;
}

int vehicle_zdt_stop_frame(uint8_t node, VehicleZdtCanFrame *out)
{
    if (node == 0U || out == 0) return 0;
    memset(out, 0, sizeof *out);
    out->ext_id = (uint32_t)node << 8;
    out->dlc = 4U;
    out->data[0] = 0xFEU;
    out->data[1] = 0x98U;
    out->data[2] = 0U;
    out->data[3] = 0x6BU;
    return 1;
}

int vehicle_zdt_frame_selftest(void)
{
    VehicleZdtCanFrame speed, stop;
    if (!vehicle_zdt_speed_frame(2U, 1U, 0x1234U, &speed) ||
        speed.ext_id != 0x200U || speed.dlc != 7U || speed.data[0] != 0xF6U ||
        speed.data[1] != 1U || speed.data[2] != 0x12U || speed.data[3] != 0x34U ||
        speed.data[4] != 10U || speed.data[6] != 0x6BU) return 0;
    if (!vehicle_zdt_stop_frame(2U, &stop) || stop.ext_id != 0x200U || stop.dlc != 4U ||
        stop.data[0] != 0xFEU || stop.data[1] != 0x98U || stop.data[3] != 0x6BU) return 0;
    return !vehicle_zdt_speed_frame(0U, 0U, 1U, &speed) &&
           !vehicle_zdt_speed_frame(1U, 2U, 1U, &speed) &&
           !vehicle_zdt_speed_frame(1U, 0U, 0U, &speed);
}
