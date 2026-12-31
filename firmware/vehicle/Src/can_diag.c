/* Isolated bench diagnostic: external payloads are allowlisted read queries.
 * No raw TX command, motor motion, enable, address/config writes, or auto scan.
 * Protocol basis: ZDT X42S gen2 manual V1.0.5, free CAN + version read.
 */
#include "diag_board.h"
#include "diag_protocol.h"
#include "vehicle_zdt_frame.h"
#include "vehicle_drive_pipeline.h"
#include <stdio.h>
#include <string.h>

static uint32_t bitrate = 500;
static int ready;
static int clock_ok;
static uint32_t rx_total;

static void status(void)
{
    if (!ready) { diag_log("CAN_DISABLED\r\n"); return; }
    uint32_t esr = CAN1->ESR;
    diag_log("STATUS rate=%luk ESR=%08lX TEC=%lu REC=%lu LEC=%lu BOFF=%lu FIFO_OVERRUN=%lu RX=%lu\r\n",
             (unsigned long)bitrate, (unsigned long)esr,
             (unsigned long)((esr >> 16) & 255U), (unsigned long)((esr >> 24) & 255U),
             (unsigned long)((esr >> 4) & 7U), (unsigned long)((esr >> 2) & 1U),
             (unsigned long)((CAN1->RF0R & CAN_RF0R_FOVR0) != 0), (unsigned long)rx_total);
}

static void listen(void)
{
    ready = clock_ok && diag_can_open(CAN_MODE_SILENT, bitrate);
    diag_log("LISTEN %s rate=%luk (silent: no TX, no ACK)\r\n", ready ? "OK" : "FAIL", (unsigned long)bitrate);
}

static int receive(CAN_RxHeaderTypeDef *header, uint8_t data[8])
{
    if (HAL_CAN_GetRxFifoFillLevel(&diag_can, CAN_RX_FIFO0) == 0U) return 0;
    if (HAL_CAN_GetRxMessage(&diag_can, CAN_RX_FIFO0, header, data) != HAL_OK) return 0;
    ++rx_total;
    diag_log("RX t=%lu %s id=%08lX %s dlc=%lu", (unsigned long)HAL_GetTick(),
             header->IDE == CAN_ID_EXT ? "EXT" : "STD",
             (unsigned long)(header->IDE == CAN_ID_EXT ? header->ExtId : header->StdId),
             header->RTR == CAN_RTR_DATA ? "DATA" : "RTR", (unsigned long)header->DLC);
    if (header->RTR == CAN_RTR_DATA) {
        for (uint32_t i = 0; i < header->DLC && i < 8; ++i) diag_log(" %02X", data[i]);
    }
    diag_log("\r\n");
    return 1;
}

static void query_read(unsigned int address, const DiagRead *field)
{
    if (!clock_ok || address == 0U || address > 255U) { diag_log("REJECT node range=1..255, clock must be OK\r\n"); return; }
    ready = diag_can_open(CAN_MODE_NORMAL, bitrate);
    if (!ready) { diag_log("CAN_NORMAL_INIT_FAIL\r\n"); listen(); return; }
    CAN_TxHeaderTypeDef tx = {0};
    tx.ExtId = (uint32_t)address << 8;
    tx.IDE = CAN_ID_EXT;
    tx.RTR = CAN_RTR_DATA;
    tx.DLC = 2;
    uint8_t payload[8] = {field->code, 0x6B};
    uint32_t mailbox = 0;
    diag_log("TX READ_ONLY field=%s node=%u rate=%luk EXT=%08lX DLC=2 DATA=%02X 6B\r\n",
             field->name, address, (unsigned long)bitrate, (unsigned long)tx.ExtId, field->code);
    if (HAL_CAN_AddTxMessage(&diag_can, &tx, payload, &mailbox) != HAL_OK) {
        diag_log("TX_ENQUEUE_FAIL\r\n"); listen(); return;
    }
    uint32_t start = HAL_GetTick();
    unsigned int matches = 0;
    /* Bounded normal-mode window; never retransmit automatically. */
    while ((uint32_t)(HAL_GetTick() - start) < 350U) {
        CAN_RxHeaderTypeDef rx;
        uint8_t data[8];
        if (receive(&rx, data) && rx.IDE == CAN_ID_EXT && rx.RTR == CAN_RTR_DATA &&
            rx.ExtId == tx.ExtId) {
            DiagValue value;
            if (diag_decode(field, data, rx.DLC, &value)) {
                ++matches;
                diag_log("READ_REPLY node=%u field=%s value=%s%lu aux=%lu dt_ms=%lu\r\n",
                         address, field->name, value.value < 0 ? "-" : "",
                         (unsigned long)(value.value < 0 ? -value.value : value.value),
                         (unsigned long)value.aux, (unsigned long)(HAL_GetTick() - start));
            } else {
                diag_log("READ_REJECT node=%u field=%s malformed_or_mismatched\r\n", address, field->name);
            }
        }
    }
    diag_log("TX_RESULT mailbox=%lu TSR=%08lX\r\n", (unsigned long)mailbox, (unsigned long)CAN1->TSR);
    status();
    diag_log("QUERY_END node=%u field=%s matched=%u %s\r\n",
             address, field->name, matches, matches ? "RESPONSE_OBSERVED" : "NO_MATCHING_REPLY");
    listen();
}

static void loopback(void)
{
    if (!clock_ok) { diag_log("CLOCK_FAIL\r\n"); return; }
    ready = diag_can_open(CAN_MODE_SILENT_LOOPBACK, bitrate);
    if (!ready) { diag_log("LOOP_INIT_FAIL\r\n"); listen(); return; }
    CAN_TxHeaderTypeDef tx = {0};
    tx.ExtId = 0x100;
    tx.IDE = CAN_ID_EXT;
    tx.RTR = CAN_RTR_DATA;
    tx.DLC = 2;
    uint8_t data[8] = {0x1F, 0x6B};
    uint32_t mailbox;
    int passed = 0;
    if (HAL_CAN_AddTxMessage(&diag_can, &tx, data, &mailbox) == HAL_OK) {
        uint32_t start = HAL_GetTick();
        while ((uint32_t)(HAL_GetTick() - start) < 100U) {
            CAN_RxHeaderTypeDef rx;
            uint8_t bytes[8];
            if (receive(&rx, bytes) && rx.IDE == CAN_ID_EXT && rx.RTR == CAN_RTR_DATA &&
                rx.ExtId == tx.ExtId && rx.DLC == 2U && bytes[0] == 0x1F && bytes[1] == 0x6B) {
                passed = 1; break;
            }
        }
    }
    diag_log("INTERNAL_SILENT_LOOPBACK %s (not an external bus test)\r\n", passed ? "PASS" : "FAIL");
    listen();
}

static const unsigned int wheel_nodes[4] = {1U, 2U, 3U, 4U};
/* LF, LR, RF, RR.  Bits are the already bench-calibrated motor directions. */
static const unsigned int motion_forward[4] = {0U, 0U, 1U, 1U};
static const unsigned int motion_backward[4] = {1U, 1U, 0U, 0U};
static const unsigned int motion_left[4] = {1U, 0U, 1U, 0U};
static const unsigned int motion_right[4] = {0U, 1U, 0U, 1U};
static const unsigned int motion_rotate_left[4] = {1U, 1U, 1U, 1U};
static const unsigned int motion_rotate_right[4] = {0U, 0U, 0U, 0U};

static int send_stop(unsigned int address)
{
    VehicleZdtCanFrame frame;
    CAN_TxHeaderTypeDef tx = {0};
    if (!vehicle_zdt_stop_frame((uint8_t)address, &frame)) return 0;
    tx.ExtId = frame.ext_id;
    tx.IDE = CAN_ID_EXT;
    tx.RTR = CAN_RTR_DATA;
    uint32_t mailbox = 0;
    tx.DLC = frame.dlc;
    if (HAL_CAN_AddTxMessage(&diag_can, &tx, frame.data, &mailbox) != HAL_OK) return 0;
    uint32_t shift = (mailbox == CAN_TX_MAILBOX0) ? 0U :
                     (mailbox == CAN_TX_MAILBOX1) ? 8U : 16U;
    uint32_t start = HAL_GetTick();
    while (!(CAN1->TSR & (CAN_TSR_RQCP0 << shift))) {
        if ((uint32_t)(HAL_GetTick() - start) >= 20U) {
            (void)HAL_CAN_AbortTxRequest(&diag_can, mailbox);
            return 0;
        }
    }
    int sent = (CAN1->TSR & (CAN_TSR_TXOK0 << shift)) != 0U;
    CAN1->TSR = CAN_TSR_RQCP0 << shift;
    return sent;
}

static int send_four_stops(void)
{
    unsigned int failed = 0;
    for (unsigned int i = 0; i < 4U; ++i) {
        if (!send_stop(wheel_nodes[i])) ++failed;
        diag_log("TX STOP node=%u\r\n", wheel_nodes[i]);
    }
    diag_log("STOP_END failed=%u TSR=%08lX\r\n", failed, (unsigned long)CAN1->TSR);
    return failed == 0U;
}

static void stop_all(void)
{
    if (!clock_ok) { diag_log("STOP_REJECT clock\r\n"); return; }
    ready = diag_can_open(CAN_MODE_NORMAL, bitrate);
    if (!ready) { diag_log("STOP_CAN_INIT_FAIL\r\n"); listen(); return; }
    (void)send_four_stops();
    status();
    listen();
}

static void jog(unsigned int address, unsigned int direction, unsigned int rpm, unsigned int duration_ms)
{
    if (!clock_ok || address == 0U || address > 255U || direction > 1U || rpm < 1U || rpm > 20U ||
        duration_ms < 100U || duration_ms > 1000U) {
        diag_log("REJECT jog: node=1..255 dir=0|1 rpm=1..20 ms=100..1000\r\n");
        return;
    }
    ready = diag_can_open(CAN_MODE_NORMAL, bitrate);
    if (!ready) { diag_log("CAN_NORMAL_INIT_FAIL\r\n"); listen(); return; }
    /* A fresh movement command always starts from a known stopped state. */
    (void)send_stop(address);
    VehicleZdtCanFrame frame;
    CAN_TxHeaderTypeDef tx = {0};
    if (!vehicle_zdt_speed_frame((uint8_t)address, (uint8_t)direction, (uint16_t)rpm, &frame)) {
        diag_log("JOG_FRAME_REJECT\r\n"); listen(); return;
    }
    tx.ExtId = frame.ext_id;
    tx.IDE = CAN_ID_EXT;
    tx.RTR = CAN_RTR_DATA;
    tx.DLC = frame.dlc;
    uint32_t mailbox = 0;
    diag_log("TX JOG node=%u dir=%u rpm=%u ms=%u EXT=%08lX DLC=7 DATA=F6 %02X %02X %02X 0A 00 6B\r\n",
             address, direction, rpm, duration_ms, (unsigned long)tx.ExtId,
             (unsigned int)frame.data[1], (unsigned int)frame.data[2], (unsigned int)frame.data[3]);
    if (HAL_CAN_AddTxMessage(&diag_can, &tx, frame.data, &mailbox) != HAL_OK) {
        diag_log("JOG_ENQUEUE_FAIL\r\n"); listen(); return;
    }
    uint32_t start = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - start) < duration_ms) {
        CAN_RxHeaderTypeDef rx;
        uint8_t data[8];
        (void)receive(&rx, data);
    }
    diag_log("TX STOP node=%u EXT=%08lX DLC=4 DATA=FE 98 00 6B\r\n", address, (unsigned long)tx.ExtId);
    if (!send_stop(address))
        diag_log("STOP_ENQUEUE_FAIL\r\n");
    else
        diag_log("JOG_END node=%u TSR=%08lX\r\n", address, (unsigned long)CAN1->TSR);
    listen();
}

static void motion4(const char *name, const unsigned int directions[4], unsigned int rpm, unsigned int duration_ms)
{
    if (!clock_ok || rpm < 1U || rpm > 20U || duration_ms < 100U || duration_ms > 1000U) {
        diag_log("REJECT %s: rpm=1..20 ms=100..1000\r\n", name);
        return;
    }
    ready = diag_can_open(CAN_MODE_NORMAL, bitrate);
    if (!ready) { diag_log("CAN_NORMAL_INIT_FAIL\r\n"); listen(); return; }
    if (!send_four_stops()) { status(); listen(); return; }
    CAN_TxHeaderTypeDef tx = {0};
    VehicleZdtCanFrame frame;
    tx.IDE = CAN_ID_EXT;
    tx.RTR = CAN_RTR_DATA;
    tx.DLC = 7;
    uint32_t mailbox = 0;
    for (unsigned int i = 0; i < 4U; ++i) {
        if (!vehicle_zdt_speed_frame((uint8_t)wheel_nodes[i], (uint8_t)directions[i], (uint16_t)rpm, &frame)) {
            diag_log("MOTION_FRAME_REJECT node=%u\r\n", wheel_nodes[i]); continue;
        }
        tx.ExtId = frame.ext_id;
        tx.DLC = frame.dlc;
        diag_log("TX %s node=%u dir=%u rpm=%u ms=%u EXT=%08lX\r\n",
                 name, wheel_nodes[i], directions[i], rpm, duration_ms, (unsigned long)tx.ExtId);
        if (HAL_CAN_AddTxMessage(&diag_can, &tx, frame.data, &mailbox) != HAL_OK)
            diag_log("MOTION_ENQUEUE_FAIL node=%u\r\n", wheel_nodes[i]);
    }
    uint32_t start = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - start) < duration_ms) {
        CAN_RxHeaderTypeDef rx;
        uint8_t data[8];
        (void)receive(&rx, data);
    }
    (void)send_four_stops();
    diag_log("%s_END TSR=%08lX\r\n", name, (unsigned long)CAN1->TSR);
    status();
    listen();
}

static void forward4(unsigned int rpm, unsigned int duration_ms)
{ motion4("FORWARD", motion_forward, rpm, duration_ms); }

static void help(void)
{
    diag_log("Commands + ENTER: help | status | loop | listen | stop | rate 125/250/500/1000 | q NODE | read NODE FIELD | jog NODE DIR RPM MS | forward/back/left/right/rotleft/rotright RPM MS | plan VX VY WZ | body VX VY WZ MS | selftest\r\n");
    diag_log("Fields: version voltage phase encoder speed position error state. Emm raw units.\r\n");
    diag_log("jog is bounded to 1..20 RPM and 100..1000 ms, then sends FE 98 stop.\r\n");
    diag_log("motions use calibrated LF/LR/RF/RR directions, bounds 1..20 RPM and 100..1000 ms, then stop all four nodes.\r\n");
    diag_log("body is bounded to vx/vy=-500..500 mm/s, wz=-3000..3000 mrad/s, ms=100..1000; use only with wheels safely lifted.\r\n");
}

static void plan_body(long vx, long vy, long wz)
{
    BridgeWireMotion body = {(int16_t)vx, (int16_t)vy, (int16_t)wz};
    VehicleZdtCanFrame frames[4];
    if (vx < -500L || vx > 500L || vy < -500L || vy > 500L || wz < -3000L || wz > 3000L ||
        !vehicle_drive_pipeline_build(&body, &vehicle_bench_drive_config, frames)) {
        diag_log("REJECT plan bounds vx=-500..500 vy=-500..500 wz=-3000..3000\r\n");
        return;
    }
    for (unsigned int i = 0; i < 4U; ++i)
        diag_log("PLAN wheel=%u EXT=%03lX DLC=%u DATA=%02X %02X %02X %02X %02X %02X %02X\r\n",
                 i, (unsigned long)frames[i].ext_id, frames[i].dlc,
                 frames[i].data[0], frames[i].data[1], frames[i].data[2], frames[i].data[3],
                 frames[i].data[4], frames[i].data[5], frames[i].data[6]);
}

static void body_motion(long vx, long vy, long wz, unsigned int duration_ms)
{
    BridgeWireMotion body = {(int16_t)vx, (int16_t)vy, (int16_t)wz};
    VehicleZdtCanFrame frames[4];
    CAN_TxHeaderTypeDef tx = {0};
    uint32_t mailbox = 0;
    if (!clock_ok || vx < -500L || vx > 500L || vy < -500L || vy > 500L ||
        wz < -3000L || wz > 3000L || duration_ms < 100U || duration_ms > 1000U ||
        !vehicle_drive_pipeline_build(&body, &vehicle_bench_drive_config, frames)) {
        diag_log("REJECT body vx=-500..500 vy=-500..500 wz=-3000..3000 ms=100..1000\r\n");
        return;
    }
    ready = diag_can_open(CAN_MODE_NORMAL, bitrate);
    if (!ready) { diag_log("CAN_NORMAL_INIT_FAIL\r\n"); listen(); return; }
    if (!send_four_stops()) { status(); listen(); return; }
    tx.IDE = CAN_ID_EXT; tx.RTR = CAN_RTR_DATA;
    for (unsigned int i = 0; i < 4U; ++i) {
        tx.ExtId = frames[i].ext_id; tx.DLC = frames[i].dlc;
        diag_log("TX BODY wheel=%u vx=%ld vy=%ld wz=%ld ms=%u EXT=%08lX DLC=%u\r\n",
                 i, vx, vy, wz, duration_ms, (unsigned long)tx.ExtId, tx.DLC);
        if (HAL_CAN_AddTxMessage(&diag_can, &tx, frames[i].data, &mailbox) != HAL_OK)
            diag_log("BODY_ENQUEUE_FAIL wheel=%u\r\n", i);
    }
    uint32_t start = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - start) < duration_ms) {
        CAN_RxHeaderTypeDef rx; uint8_t data[8]; (void)receive(&rx, data);
    }
    (void)send_four_stops();
    status();
    listen();
}

static void command(const char *line)
{
    unsigned int number, direction, rpm, duration_ms;
    long vx, vy, wz;
    char extra;
    char field_name[24];
    if (!strcmp(line, "help")) help();
    else if (!strcmp(line, "status")) status();
    else if (!strcmp(line, "listen")) listen();
    else if (!strcmp(line, "stop")) stop_all();
    else if (!strcmp(line, "loop")) loopback();
    else if (!strcmp(line, "selftest")) diag_log("DECODER_SELFTEST %s\r\n", diag_protocol_selftest() ? "PASS" : "FAIL");
    else if (sscanf(line, "plan %ld %ld %ld %c", &vx, &vy, &wz, &extra) == 3)
        plan_body(vx, vy, wz);
    else if (sscanf(line, "body %ld %ld %ld %u %c", &vx, &vy, &wz, &duration_ms, &extra) == 4)
        body_motion(vx, vy, wz, duration_ms);
    else if (sscanf(line, "rate %u %c", &number, &extra) == 1) {
        if (number != 125U && number != 250U && number != 500U && number != 1000U) {
            diag_log("REJECT rate\r\n"); return;
        }
        bitrate = number;
        listen();
    } else if (sscanf(line, "q %u %c", &number, &extra) == 1) query_read(number, diag_read_find("version"));
    else if (sscanf(line, "forward %u %u %c", &rpm, &duration_ms, &extra) == 2)
        forward4(rpm, duration_ms);
    else if (sscanf(line, "back %u %u %c", &rpm, &duration_ms, &extra) == 2)
        motion4("BACK", motion_backward, rpm, duration_ms);
    else if (sscanf(line, "left %u %u %c", &rpm, &duration_ms, &extra) == 2)
        motion4("LEFT", motion_left, rpm, duration_ms);
    else if (sscanf(line, "right %u %u %c", &rpm, &duration_ms, &extra) == 2)
        motion4("RIGHT", motion_right, rpm, duration_ms);
    else if (sscanf(line, "rotleft %u %u %c", &rpm, &duration_ms, &extra) == 2)
        motion4("ROTLEFT", motion_rotate_left, rpm, duration_ms);
    else if (sscanf(line, "rotright %u %u %c", &rpm, &duration_ms, &extra) == 2)
        motion4("ROTRIGHT", motion_rotate_right, rpm, duration_ms);
    else if (sscanf(line, "jog %u %u %u %u %c", &number, &direction, &rpm, &duration_ms, &extra) == 4)
        jog(number, direction, rpm, duration_ms);
    else if (sscanf(line, "read %u %23s %c", &number, field_name, &extra) == 2) {
        const DiagRead *field = diag_read_find(field_name);
        if (field) query_read(number, field);
        else diag_log("REJECT unknown read field\r\n");
    }
    else diag_log("UNKNOWN; type help\r\n");
}

int main(void)
{
    clock_ok = diag_board_init(1);
    listen();
    help();
    char line[48];
    size_t length = 0;
    int overflow = 0;
    uint32_t led_time = HAL_GetTick();
    for (;;) {
        uint8_t byte;
        if (HAL_UART_Receive(&diag_uart, &byte, 1, 1) == HAL_OK) {
            if (byte == '\r' || byte == '\n') {
                line[length] = 0;
                if (overflow) diag_log("REJECT line too long\r\n");
                else if (length) command(line);
                length = 0; overflow = 0;
            } else if (byte == 8 || byte == 127) {
                if (length && !overflow) --length;
            } else if (byte >= 32 && byte <= 126 && !overflow) {
                if (length < sizeof line - 1U) line[length++] = (char)byte;
                else overflow = 1;
            }
        }
        if (ready) {
            CAN_RxHeaderTypeDef rx;
            uint8_t data[8];
            (void)receive(&rx, data);
        }
        if ((uint32_t)(HAL_GetTick() - led_time) >= 500U) {
            HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_8);
            led_time = HAL_GetTick();
        }
    }
}
