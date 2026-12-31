#ifndef VEHICLE_CHASSIS_H
#define VEHICLE_CHASSIS_H

#include "vehicle_drive_pipeline.h"
#include "wheel_feedback.h"

#define LX01_WATCHDOG_MS 160U
#define LX01_OUTPUT_MS 20U
/* Offline candidates, not measured stopping times or encoder noise bounds. */
#define LX01_PROGRESS_MS 240U
#define LX01_PROGRESS_COUNTS 4
#define LX01_FAULT_ESTOP 0x10U

typedef int (*VehicleCanSend)(const VehicleZdtCanFrame *frame);

typedef struct {
    VehicleMotionSafety safety;
    uint32_t last_output_ms;
    uint32_t frame_started_ms;
    int32_t target_rpm[4];
    int32_t ramp_q8[4];
    int64_t progress_count[4];
    uint32_t progress_ms[4];
    uint32_t checked_sequence;
    uint8_t latched_faults; /* bits 0..3: no progress FL/FR/RL/RR; bit 4: E-stop */
    uint8_t armed;
    uint8_t moving;
    uint8_t needs_stop;
} VehicleChassis;

void vehicle_chassis_init(VehicleChassis *car);
/* Main-loop input only. The next tick requests all stops. Only init clears
   the latch; no wire command, automatic recovery or board pin is assigned. */
void vehicle_chassis_estop(VehicleChassis *car);
void vehicle_chassis_rx_fault(VehicleChassis *car);
void vehicle_chassis_feed(VehicleChassis *car, uint8_t byte, uint32_t received_ms);
/* Returns zero if a CAN transfer failed. The caller discards queued UART input
   before retrying. After a fault all four stops must succeed before motion. */
int vehicle_chassis_tick(VehicleChassis *car, uint32_t now_ms, const WheelPoll *poll,
                         VehicleCanSend send);

#endif
