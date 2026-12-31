#ifndef VEHICLE_ZDT_FRAME_H
#define VEHICLE_ZDT_FRAME_H

#include <stdint.h>

typedef struct {
    uint32_t ext_id;
    uint8_t dlc;
    uint8_t data[8];
} VehicleZdtCanFrame;

int vehicle_zdt_speed_frame(uint8_t node, uint8_t direction, uint16_t rpm,
                            VehicleZdtCanFrame *out);
int vehicle_zdt_stop_frame(uint8_t node, VehicleZdtCanFrame *out);
int vehicle_zdt_frame_selftest(void);

#endif
