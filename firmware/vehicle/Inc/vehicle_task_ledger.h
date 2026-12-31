#ifndef VEHICLE_TASK_LEDGER_H
#define VEHICLE_TASK_LEDGER_H

#include <stdint.h>

#define VEHICLE_LEDGER_BATCHES 2U
#define VEHICLE_LEDGER_ITEMS 3U

typedef enum {
    LEDGER_ITEM_SOURCE,
    LEDGER_ITEM_CARRIED,
    LEDGER_ITEM_ROUGHING,
    LEDGER_ITEM_STAGED,
    LEDGER_ITEM_UNKNOWN,
    LEDGER_ITEM_RECOVERED
} VehicleLedgerItemState;

typedef enum {
    LEDGER_ACTIVE,
    LEDGER_COMPLETE,
    LEDGER_LOCKED
} VehicleLedgerStatus;

typedef enum {
    LEDGER_OK,
    LEDGER_CONFIG,
    LEDGER_SEQUENCE,
    LEDGER_DUPLICATE,
    LEDGER_ORDER,
    LEDGER_SLOT,
    LEDGER_COLOR,
    LEDGER_BATCH,
    LEDGER_UNKNOWN,
    LEDGER_DONE
} VehicleLedgerFault;

typedef enum {
    LEDGER_PICK_CONFIRMED,
    LEDGER_ROUGHING_PLACED,
    LEDGER_ROUGHING_RECOVERED,
    LEDGER_STAGED
} VehicleLedgerEventType;

typedef struct {
    uint32_t sequence;
    uint8_t batch, item, color, slot;
    VehicleLedgerEventType type;
} VehicleLedgerEvent;

typedef struct {
    VehicleLedgerStatus status;
    VehicleLedgerFault fault;
    uint8_t current_batch, have_sequence;
    uint32_t last_sequence;
    uint8_t colors[VEHICLE_LEDGER_BATCHES][VEHICLE_LEDGER_ITEMS];
    uint8_t roughing_slots[VEHICLE_LEDGER_BATCHES][VEHICLE_LEDGER_ITEMS];
    uint8_t staging_slots[VEHICLE_LEDGER_BATCHES][VEHICLE_LEDGER_ITEMS];
    VehicleLedgerItemState states[VEHICLE_LEDGER_BATCHES][VEHICLE_LEDGER_ITEMS];
} VehicleTaskLedger;

int vehicle_task_ledger_init(VehicleTaskLedger *ledger,
                             const uint8_t colors[VEHICLE_LEDGER_BATCHES][VEHICLE_LEDGER_ITEMS],
                             const uint8_t roughing_slots[VEHICLE_LEDGER_BATCHES][VEHICLE_LEDGER_ITEMS],
                             const uint8_t staging_slots[VEHICLE_LEDGER_BATCHES][VEHICLE_LEDGER_ITEMS]);
int vehicle_task_ledger_apply(VehicleTaskLedger *ledger, const VehicleLedgerEvent *event);
int vehicle_task_ledger_mark_unknown(VehicleTaskLedger *ledger, uint8_t batch, uint8_t item);

#endif
