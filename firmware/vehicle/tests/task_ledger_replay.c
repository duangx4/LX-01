#include "vehicle_task_ledger.h"
#include <assert.h>
#include <string.h>

static VehicleTaskLedger ledger;
static const uint8_t colors[2][3] = {{2, 1, 3}, {3, 2, 1}};
static const uint8_t roughing[2][3] = {{3, 1, 2}, {3, 1, 2}};
static const uint8_t staging[2][3] = {{3, 1, 2}, {1, 2, 3}};

static void init(void)
{
    assert(vehicle_task_ledger_init(&ledger, colors, roughing, staging));
}

static VehicleLedgerEvent event(uint32_t seq, uint8_t batch, uint8_t item,
                                VehicleLedgerEventType type, uint8_t slot)
{
    VehicleLedgerEvent value = {seq, batch, item, colors[batch][item], slot, type};
    return value;
}

static int apply_event(uint32_t seq, uint8_t batch, uint8_t item,
                       VehicleLedgerEventType type, uint8_t slot)
{
    VehicleLedgerEvent value = event(seq, batch, item, type, slot);
    return vehicle_task_ledger_apply(&ledger, &value);
}

static void first_batch_and_switch(void)
{
    init();
    for (uint8_t i = 0; i < 3; ++i)
        assert(apply_event(1 + i, 0, i, LEDGER_PICK_CONFIRMED, 0));
    for (uint8_t i = 0; i < 3; ++i)
        assert(apply_event(4 + i, 0, i, LEDGER_ROUGHING_PLACED, roughing[0][i]));
    for (uint8_t i = 0; i < 3; ++i)
        assert(apply_event(7 + i, 0, i, LEDGER_ROUGHING_RECOVERED, roughing[0][i]));
    for (uint8_t i = 0; i < 3; ++i)
        assert(apply_event(10 + i, 0, i, LEDGER_STAGED, staging[0][i]));
    assert(ledger.status == LEDGER_ACTIVE && ledger.current_batch == 1);
}

static void complete_second_batch(void)
{
    first_batch_and_switch();
    for (uint8_t item = 0; item < 3; ++item) {
        assert(apply_event(100 + item * 4, 1, item, LEDGER_PICK_CONFIRMED, 0));
        assert(apply_event(101 + item * 4, 1, item, LEDGER_ROUGHING_PLACED, roughing[1][item]));
        assert(apply_event(102 + item * 4, 1, item, LEDGER_ROUGHING_RECOVERED, roughing[1][item]));
        assert(apply_event(103 + item * 4, 1, item, LEDGER_STAGED, staging[1][item]));
    }
    assert(ledger.status == LEDGER_COMPLETE);
    assert(!apply_event(200, 1, 0, LEDGER_PICK_CONFIRMED, 0));
    assert(ledger.fault == LEDGER_DONE);
}

static void duplicate_and_order_lock(void)
{
    init();
    VehicleLedgerEvent pick = event(1, 0, 0, LEDGER_PICK_CONFIRMED, 0);
    assert(vehicle_task_ledger_apply(&ledger, &pick));
    assert(!vehicle_task_ledger_apply(&ledger, &pick));
    assert(ledger.status == LEDGER_LOCKED && ledger.fault == LEDGER_DUPLICATE);
    init();
    assert(apply_event(41, 0, 1, LEDGER_PICK_CONFIRMED, 0));
    assert(!apply_event(12, 0, 2, LEDGER_PICK_CONFIRMED, 0));
    assert(ledger.status == LEDGER_LOCKED && ledger.fault == LEDGER_SEQUENCE);
    init();
    assert(!apply_event(1, 0, 0, LEDGER_STAGED, 3));
    assert(ledger.status == LEDGER_LOCKED && ledger.fault == LEDGER_ORDER);
    init();
    assert(apply_event(1, 0, 0, LEDGER_PICK_CONFIRMED, 0));
    assert(!apply_event(2, 0, 0, LEDGER_STAGED, 3));
    assert(ledger.status == LEDGER_LOCKED && ledger.fault == LEDGER_ORDER);
    init();
    assert(apply_event(1, 0, 0, LEDGER_PICK_CONFIRMED, 0));
    assert(apply_event(2, 0, 0, LEDGER_ROUGHING_PLACED, 3));
    assert(apply_event(3, 0, 0, LEDGER_ROUGHING_RECOVERED, 3));
    assert(!apply_event(4, 0, 0, LEDGER_ROUGHING_PLACED, 3));
    assert(ledger.status == LEDGER_LOCKED && ledger.fault == LEDGER_ORDER);
}

static void wrong_data_and_cross_batch_lock(void)
{
    init();
    VehicleLedgerEvent wrong_color = event(1, 0, 0, LEDGER_PICK_CONFIRMED, 0);
    wrong_color.color = 6;
    assert(!vehicle_task_ledger_apply(&ledger, &wrong_color));
    assert(ledger.fault == LEDGER_COLOR);
    init();
    assert(!apply_event(1, 1, 0, LEDGER_PICK_CONFIRMED, 0));
    assert(ledger.fault == LEDGER_BATCH);
    init();
    assert(vehicle_task_ledger_mark_unknown(&ledger, 0, 1) == 0);
    assert(ledger.status == LEDGER_LOCKED && ledger.fault == LEDGER_UNKNOWN);
}

static void invalid_configuration_rejected(void)
{
    uint8_t bad_colors[2][3] = {{1, 1, 2}, {1, 2, 1}};
    assert(!vehicle_task_ledger_init(&ledger, bad_colors, roughing, staging));
    uint8_t bad_slots[2][3] = {{1, 1, 3}, {1, 2, 3}};
    assert(!vehicle_task_ledger_init(&ledger, colors, bad_slots, staging));
}

int main(int argc, char **argv)
{
    if (argc != 2) return 1;
#define RUN(name) if (!strcmp(argv[1], #name)) { name(); return 0; }
    RUN(first_batch_and_switch)
    RUN(complete_second_batch)
    RUN(duplicate_and_order_lock)
    RUN(wrong_data_and_cross_batch_lock)
    RUN(invalid_configuration_rejected)
    return 1;
}
