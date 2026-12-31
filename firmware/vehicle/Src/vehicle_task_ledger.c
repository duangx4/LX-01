#include "vehicle_task_ledger.h"
#include <string.h>

static int permutation(const uint8_t values[VEHICLE_LEDGER_ITEMS])
{
    uint8_t seen = 0U;
    for (uint8_t i = 0U; i < VEHICLE_LEDGER_ITEMS; ++i) {
        if (values[i] < 1U || values[i] > VEHICLE_LEDGER_ITEMS) return 0;
        uint8_t bit = (uint8_t)(1U << (values[i] - 1U));
        if (seen & bit) return 0;
        seen = (uint8_t)(seen | bit);
    }
    return seen == 0x07U;
}

static int same_colors(const uint8_t left[VEHICLE_LEDGER_ITEMS],
                       const uint8_t right[VEHICLE_LEDGER_ITEMS])
{
    for (uint8_t i = 0U; i < VEHICLE_LEDGER_ITEMS; ++i) {
        uint8_t found = 0U;
        for (uint8_t j = 0U; j < VEHICLE_LEDGER_ITEMS; ++j)
            if (left[i] == right[j]) found = 1U;
        if (!found) return 0;
    }
    return 1;
}

static int distinct_colors(const uint8_t values[VEHICLE_LEDGER_ITEMS])
{
    for (uint8_t i = 0U; i < VEHICLE_LEDGER_ITEMS; ++i)
        for (uint8_t j = (uint8_t)(i + 1U); j < VEHICLE_LEDGER_ITEMS; ++j)
            if (values[i] == values[j]) return 0;
    return 1;
}

static int fail(VehicleTaskLedger *ledger, VehicleLedgerFault fault)
{
    ledger->fault = fault;
    ledger->status = LEDGER_LOCKED;
    return 0;
}

int vehicle_task_ledger_init(VehicleTaskLedger *ledger,
                             const uint8_t colors[VEHICLE_LEDGER_BATCHES][VEHICLE_LEDGER_ITEMS],
                             const uint8_t roughing_slots[VEHICLE_LEDGER_BATCHES][VEHICLE_LEDGER_ITEMS],
                             const uint8_t staging_slots[VEHICLE_LEDGER_BATCHES][VEHICLE_LEDGER_ITEMS])
{
    if (!ledger || !colors || !roughing_slots || !staging_slots) return 0;
    memset(ledger, 0, sizeof *ledger);
    for (uint8_t batch = 0U; batch < VEHICLE_LEDGER_BATCHES; ++batch) {
        for (uint8_t item = 0U; item < VEHICLE_LEDGER_ITEMS; ++item) {
            if (colors[batch][item] < 1U || colors[batch][item] > 6U)
                return 0;
            ledger->colors[batch][item] = colors[batch][item];
            ledger->roughing_slots[batch][item] = roughing_slots[batch][item];
            ledger->staging_slots[batch][item] = staging_slots[batch][item];
            ledger->states[batch][item] = LEDGER_ITEM_SOURCE;
        }
        if (!distinct_colors(colors[batch]) ||
            !permutation(roughing_slots[batch]) || !permutation(staging_slots[batch]))
            return 0;
    }
    if (!same_colors(colors[0], colors[1])) return 0;
    ledger->status = LEDGER_ACTIVE;
    ledger->fault = LEDGER_OK;
    return 1;
}

int vehicle_task_ledger_apply(VehicleTaskLedger *ledger, const VehicleLedgerEvent *event)
{
    if (!ledger || !event) return 0;
    if (ledger->status == LEDGER_LOCKED) return 0;
    if (ledger->status == LEDGER_COMPLETE) {
        ledger->fault = LEDGER_DONE;
        return 0;
    }
    if (event->batch >= VEHICLE_LEDGER_BATCHES || event->item >= VEHICLE_LEDGER_ITEMS)
        return fail(ledger, LEDGER_BATCH);
    if (event->batch != ledger->current_batch) return fail(ledger, LEDGER_BATCH);
    if (ledger->have_sequence && event->sequence <= ledger->last_sequence)
        return fail(ledger, event->sequence == ledger->last_sequence ?
                    LEDGER_DUPLICATE : LEDGER_SEQUENCE);
    if (event->color != ledger->colors[event->batch][event->item])
        return fail(ledger, LEDGER_COLOR);

    VehicleLedgerItemState *state = &ledger->states[event->batch][event->item];
    switch (event->type) {
    case LEDGER_PICK_CONFIRMED:
        if (*state != LEDGER_ITEM_SOURCE || event->slot != 0U)
            return fail(ledger, *state == LEDGER_ITEM_SOURCE ? LEDGER_SLOT : LEDGER_ORDER);
        *state = LEDGER_ITEM_CARRIED;
        break;
    case LEDGER_ROUGHING_PLACED:
        if (*state != LEDGER_ITEM_CARRIED ||
            event->slot != ledger->roughing_slots[event->batch][event->item])
            return fail(ledger, *state == LEDGER_ITEM_CARRIED ? LEDGER_SLOT : LEDGER_ORDER);
        *state = LEDGER_ITEM_ROUGHING;
        break;
    case LEDGER_ROUGHING_RECOVERED:
        if (*state != LEDGER_ITEM_ROUGHING ||
            event->slot != ledger->roughing_slots[event->batch][event->item])
            return fail(ledger, *state == LEDGER_ITEM_ROUGHING ? LEDGER_SLOT : LEDGER_ORDER);
        *state = LEDGER_ITEM_RECOVERED;
        break;
    case LEDGER_STAGED:
        if (*state != LEDGER_ITEM_RECOVERED ||
            event->slot != ledger->staging_slots[event->batch][event->item])
            return fail(ledger, *state == LEDGER_ITEM_RECOVERED ? LEDGER_SLOT : LEDGER_ORDER);
        *state = LEDGER_ITEM_STAGED;
        break;
    default:
        return fail(ledger, LEDGER_CONFIG);
    }

    ledger->have_sequence = 1U;
    ledger->last_sequence = event->sequence;
    if (event->type == LEDGER_STAGED) {
        uint8_t complete = 1U;
        for (uint8_t item = 0U; item < VEHICLE_LEDGER_ITEMS; ++item)
            if (ledger->states[event->batch][item] != LEDGER_ITEM_STAGED) complete = 0U;
        if (complete) {
            if (event->batch + 1U == VEHICLE_LEDGER_BATCHES) {
                ledger->status = LEDGER_COMPLETE;
            } else {
                ledger->current_batch = (uint8_t)(event->batch + 1U);
            }
        }
    }
    ledger->fault = LEDGER_OK;
    return 1;
}

int vehicle_task_ledger_mark_unknown(VehicleTaskLedger *ledger, uint8_t batch, uint8_t item)
{
    if (!ledger) return 0;
    if (batch >= VEHICLE_LEDGER_BATCHES || item >= VEHICLE_LEDGER_ITEMS)
        return fail(ledger, LEDGER_BATCH);
    if (ledger->status != LEDGER_ACTIVE || batch != ledger->current_batch)
        return fail(ledger, LEDGER_BATCH);
    ledger->states[batch][item] = LEDGER_ITEM_UNKNOWN;
    return fail(ledger, LEDGER_UNKNOWN);
}
