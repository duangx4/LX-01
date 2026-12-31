/* Raspberry Pi binary link and four-wheel drive image for the STM32F405RG. */
#include "diag_board.h"
#include "vehicle_chassis.h"
#include "wheel_feedback.h"
#include <string.h>

typedef struct {
    uint32_t arrived_ms;
    uint8_t byte;
} ReceivedByte;

/* One producer (USART2 ISR) and one consumer (main). 255 usable bytes
   cover 22 ms at line rate. Never use time spent in this queue as freshness. */
static volatile ReceivedByte rx_queue[256];
static volatile uint8_t rx_read, rx_write, rx_error;
static uint8_t tx_frame[WHEEL_REPORT_SIZE];
static volatile uint8_t tx_offset = WHEEL_REPORT_SIZE;

void USART2_IRQHandler(void)
{
    uint32_t status = USART2->SR;
    if (status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        (void)USART2->DR; /* SR then DR clears receive errors */
        rx_error = 1U;
    } else if (status & USART_SR_RXNE) {
        uint8_t byte = (uint8_t)USART2->DR;
        uint8_t next = (uint8_t)(rx_write + 1U);
        if (next == rx_read) {
            rx_error = 1U;
        } else {
            rx_queue[rx_write].arrived_ms = HAL_GetTick();
            rx_queue[rx_write].byte = byte;
            rx_write = next;
        }
    }
    if ((status & USART_SR_TXE) && (USART2->CR1 & USART_CR1_TXEIE)) {
        USART2->DR = tx_frame[tx_offset++];
        if (tx_offset == WHEEL_REPORT_SIZE) __HAL_UART_DISABLE_IT(&diag_uart, UART_IT_TXE);
    }
}

static void publish_feedback(const uint8_t *frame)
{
    if (tx_offset != WHEEL_REPORT_SIZE) return;
    memcpy(tx_frame, frame, WHEEL_REPORT_SIZE);
    tx_offset = 0U;
    __HAL_UART_ENABLE_IT(&diag_uart, UART_IT_TXE);
}

static int query_position(const VehicleZdtCanFrame *frame)
{
    /* Keep a mailbox free for drive commands. Feedback never waits for CAN. */
    if (HAL_CAN_GetTxMailboxesFreeLevel(&diag_can) < 2U) return 0;
    CAN_TxHeaderTypeDef header = {.ExtId = frame->ext_id, .IDE = CAN_ID_EXT,
                                  .RTR = CAN_RTR_DATA, .DLC = frame->dlc};
    uint32_t mailbox;
    uint8_t data[8];
    memcpy(data, frame->data, sizeof data);
    return HAL_CAN_AddTxMessage(&diag_can, &header, data, &mailbox) == HAL_OK;
}

static void service_feedback(WheelPoll *poll)
{
    /* Limit FIFO work to its hardware depth to keep RX floods bounded. */
    for (unsigned int i = 0; i < 3U && HAL_CAN_GetRxFifoFillLevel(&diag_can, CAN_RX_FIFO0); ++i) {
        CAN_RxHeaderTypeDef header;
        uint8_t data[8];
        if (HAL_CAN_GetRxMessage(&diag_can, CAN_RX_FIFO0, &header, data) != HAL_OK) break;
        if (header.IDE == CAN_ID_EXT && header.RTR == CAN_RTR_DATA)
            wheel_poll_response(poll, HAL_GetTick(), header.ExtId, data, header.DLC);
    }
    wheel_poll_tick(poll, HAL_GetTick(), query_position, publish_feedback);
}

static void discard_rx(void)
{
    __disable_irq();
    rx_read = rx_write;
    rx_error = 0U;
    __enable_irq();
}

static int send_wheel(const VehicleZdtCanFrame *frame)
{
    CAN_TxHeaderTypeDef header = {0};
    header.ExtId = frame->ext_id;
    header.IDE = CAN_ID_EXT;
    header.RTR = CAN_RTR_DATA;
    header.DLC = frame->dlc;
    uint32_t mailbox;
    uint8_t data[8];
    for (unsigned int i = 0; i < 8U; ++i) data[i] = frame->data[i];
    if (HAL_CAN_AddTxMessage(&diag_can, &header, data, &mailbox) != HAL_OK)
        return 0;

    /* RQCP/TXOK bits are eight bits apart per mailbox. Checking TXOK
       distinguishes a bus transmission from an item only queued in bxCAN. */
    uint32_t shift = mailbox == CAN_TX_MAILBOX0 ? 0U :
                     mailbox == CAN_TX_MAILBOX1 ? 8U : 16U;
    uint32_t started_ms = HAL_GetTick();
    while (!(CAN1->TSR & (CAN_TSR_RQCP0 << shift))) {
        if ((uint32_t)(HAL_GetTick() - started_ms) >= 3U) {
            (void)HAL_CAN_AbortTxRequest(&diag_can, mailbox);
            return 0;
        }
    }
    int success = (CAN1->TSR & (CAN_TSR_TXOK0 << shift)) != 0U;
    CAN1->TSR = CAN_TSR_RQCP0 << shift;
    return success;
}

int main(void)
{
    VehicleChassis car;
    WheelPoll poll = {0};
    vehicle_chassis_init(&car);
    if (!diag_board_init(0)) {
        for (;;) __WFI();
    }
    HAL_NVIC_SetPriority(USART2_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    __HAL_UART_ENABLE_IT(&diag_uart, UART_IT_RXNE);
    __HAL_UART_ENABLE_IT(&diag_uart, UART_IT_ERR);

    int can_ready = 0;
    for (;;) {
        if (!can_ready) {
            if (!chassis_can_open(500U)) {
                HAL_Delay(20U);
                continue;
            }
            vehicle_chassis_rx_fault(&car);
            discard_rx();
            wheel_poll_restart(&poll);
            can_ready = 1;
        }
        if (rx_error) {
            discard_rx();
            vehicle_chassis_rx_fault(&car);
        } else if (rx_read != rx_write) {
            ReceivedByte entry = rx_queue[rx_read];
            rx_read++;
            vehicle_chassis_feed(&car, entry.byte, entry.arrived_ms);
        }
        if (!vehicle_chassis_tick(&car, HAL_GetTick(), &poll, send_wheel)) {
            vehicle_chassis_rx_fault(&car);
            discard_rx();
            can_ready = 0;
            HAL_Delay(5U);
        } else {
            service_feedback(&poll);
        }
    }
}
