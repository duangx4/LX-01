/* DM-J4310-2EC V1.2 manual V1.4 pp.15-19. Bench, register reads only. */
#include "diag_board.h"
#include <string.h>

static CAN_HandleTypeDef bus;
static const uint8_t registers[] = {0x3c, 0x0e, 0x24, 0x50, 0x51, 0x3d, 0x3e};

static int open_bus(void)
{
    /* CAN2 depends on CAN1's clock and shared filter RAM, not its GPIOs. */
    __HAL_RCC_CAN1_CLK_ENABLE();
    __HAL_RCC_CAN2_CLK_ENABLE();
    bus.Instance = CAN2;
    bus.Init.Prescaler = 3; /* APB1 42 MHz / (3 * 14) = 1 Mbps */
    bus.Init.Mode = CAN_MODE_NORMAL;
    bus.Init.SyncJumpWidth = CAN_SJW_1TQ;
    bus.Init.TimeSeg1 = CAN_BS1_11TQ;
    bus.Init.TimeSeg2 = CAN_BS2_2TQ;
    bus.Init.AutoRetransmission = DISABLE;
    if (HAL_CAN_Init(&bus) != HAL_OK) return 0;
    CAN_FilterTypeDef f = {0};
    f.FilterBank = f.SlaveStartFilterBank = 14;
    f.FilterScale = CAN_FILTERSCALE_32BIT;
    f.FilterMode = CAN_FILTERMODE_IDMASK;
    f.FilterMaskIdHigh = 0xffe0; /* standard data, Master ID 0 */
    f.FilterMaskIdLow = 6;
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterActivation = ENABLE;
    if (HAL_CAN_ConfigFilter(&bus, &f) != HAL_OK) return 0;
    GPIO_InitTypeDef pins = {0};
    pins.Pin = GPIO_PIN_12 | GPIO_PIN_13;
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Pull = GPIO_PULLUP;
    pins.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    pins.Alternate = GPIO_AF9_CAN2;
    HAL_GPIO_Init(GPIOB, &pins);
    return HAL_CAN_Start(&bus) == HAL_OK;
}

static int read_one(uint8_t rid)
{
    CAN_TxHeaderTypeDef tx = {.StdId=0x7ff, .IDE=CAN_ID_STD, .RTR=CAN_RTR_DATA, .DLC=4};
    uint8_t query[8] = {1, 0, 0x33, rid};
    uint32_t box;
    if (HAL_CAN_GetRxFifoFillLevel(&bus, CAN_RX_FIFO0) || (CAN2->RF0R & CAN_RF0R_FOVR0)) {
        diag_log("BUS_NOT_QUIET\r\n");
        return 0;
    }
    diag_log("TX 7FF 4 01 00 33 %02X\r\n", rid);
    if (HAL_CAN_AddTxMessage(&bus, &tx, query, &box) != HAL_OK) return 0;
    uint32_t start = HAL_GetTick();
    while (HAL_CAN_IsTxMessagePending(&bus, box)) {
        if (HAL_GetTick() - start >= 10U) {
            HAL_CAN_AbortTxRequest(&bus, box);
            diag_log("TX_TIMEOUT\r\n");
            return 0;
        }
    }
    uint32_t shift = 8U * __builtin_ctz(box);
    uint32_t tsr = CAN2->TSR;
    CAN2->TSR = CAN_TSR_RQCP0 << shift;
    if (!(tsr & (CAN_TSR_TXOK0 << shift))) {
        diag_log("TX_FAIL TSR=%08lX\r\n", (unsigned long)tsr);
        return 0;
    }
    while (!HAL_CAN_GetRxFifoFillLevel(&bus, CAN_RX_FIFO0)) {
        if (HAL_GetTick() - start >= 100U) {
            diag_log("RX_TIMEOUT\r\n");
            return 0;
        }
    }
    CAN_RxHeaderTypeDef rx;
    uint8_t data[8];
    if (HAL_CAN_GetRxMessage(&bus, CAN_RX_FIFO0, &rx, data) != HAL_OK) return 0;
    diag_log("RX %03lX %lu %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
             (unsigned long)rx.StdId, (unsigned long)rx.DLC, data[0], data[1], data[2],
             data[3], data[4], data[5], data[6], data[7]);
    return rx.IDE == CAN_ID_STD && rx.RTR == CAN_RTR_DATA && rx.StdId == 0 &&
           rx.DLC == 8 && !memcmp(data, query, 4) && !(CAN2->RF0R & CAN_RF0R_FOVR0);
}

int main(void)
{
    if (!diag_board_init(0)) for (;;) __WFI();
    int ready = open_bus();
    char line[16];
    size_t used = 0;
    for (;;) {
        uint8_t c;
        if (HAL_UART_Receive(&diag_uart, &c, 1, 100) != HAL_OK) continue;
        if (c != '\r' && c != '\n') {
            if (used < sizeof line) line[used++] = (char)c;
            continue;
        }
        if (used == 6 && !memcmp(line, "m7info", 6)) {
            diag_log("M7_RO_V1 ready=%d BTR=%08lX ESR=%08lX PB=%04lX\r\n", ready,
                     (unsigned long)CAN2->BTR, (unsigned long)CAN2->ESR, (unsigned long)GPIOB->IDR);
        } else if (ready && used == 6 && !memcmp(line, "m7read", 6)) {
            unsigned int n = 0;
            while (n < sizeof registers && read_one(registers[n])) {
                ++n;
                HAL_Delay(20);
            }
            diag_log("DONE n=%u ESR=%08lX FIFO=%08lX\r\n", n, (unsigned long)CAN2->ESR,
                     (unsigned long)CAN2->RF0R);
        }
        used = 0;
    }
}
