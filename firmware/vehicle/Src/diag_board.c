/* Hand-written bench board support; not CubeMX generated code. */
#include "diag_board.h"
#include <stdarg.h>
#include <stdio.h>

CAN_HandleTypeDef diag_can;
UART_HandleTypeDef diag_uart;
static int can_open;

void SysTick_Handler(void) { HAL_IncTick(); }

void diag_log(const char *format, ...)
{
    char buffer[240];
    va_list args;
    va_start(args, format);
    int n = vsnprintf(buffer, sizeof buffer, format, args);
    va_end(args);
    if (n > 0) {
        size_t length = (size_t)n < sizeof buffer ? (size_t)n : sizeof buffer - 1U;
        (void)HAL_UART_Transmit(&diag_uart, (uint8_t *)buffer, (uint16_t)length, 100);
    }
}

int diag_board_init(int print_banner)
{
    HAL_Init();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    /* Keep UART alive on HSI if HSE fails; never enable CAN on fallback. */
    RCC_OscInitTypeDef osc = {0};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 8;
    osc.PLL.PLLN = 336;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = 7;
    int clock_ok = HAL_RCC_OscConfig(&osc) == HAL_OK;
    if (clock_ok) {
        RCC_ClkInitTypeDef clk = {0};
        clk.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                        RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
        clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
        clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
        clk.APB1CLKDivider = RCC_HCLK_DIV4;
        clk.APB2CLKDivider = RCC_HCLK_DIV2;
        clock_ok = HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) == HAL_OK;
    }

    __HAL_RCC_USART2_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &gpio);
    diag_uart.Instance = USART2;
    diag_uart.Init.BaudRate = 115200;
    diag_uart.Init.WordLength = UART_WORDLENGTH_8B;
    diag_uart.Init.StopBits = UART_STOPBITS_1;
    diag_uart.Init.Parity = UART_PARITY_NONE;
    diag_uart.Init.Mode = UART_MODE_TX_RX;
    diag_uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    diag_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&diag_uart) != HAL_OK) return 0;
    gpio.Pin = GPIO_PIN_8;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);
    if (print_banner) {
        diag_log("\r\nF405 CAN READ-ONLY DIAG v2; UART2 PA2/PA3 115200 8N1\r\n");
        diag_log("CLOCK HSE_EXPECTED=8000000 SYS=%lu PCLK1=%lu %s\r\n",
                 (unsigned long)HAL_RCC_GetSysClockFreq(),
                 (unsigned long)HAL_RCC_GetPCLK1Freq(), clock_ok ? "OK" : "FAIL_CAN_DISABLED");
    }
    return clock_ok && HAL_RCC_GetPCLK1Freq() == 42000000U;
}

void diag_can_close(void)
{
    if (can_open) {
        (void)HAL_CAN_AbortTxRequest(&diag_can, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
        (void)HAL_CAN_Stop(&diag_can);
        (void)HAL_CAN_DeInit(&diag_can);
        can_open = 0;
    }
    __HAL_RCC_CAN1_FORCE_RESET();
    __HAL_RCC_CAN1_RELEASE_RESET();
    __HAL_RCC_CAN1_CLK_DISABLE();
    /* During reset/reconfigure keep external TXD recessive. */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);
}

static int open_can(uint32_t mode, uint32_t kbps, int wheels_only)
{
    diag_can_close();
    if (kbps != 125U && kbps != 250U && kbps != 500U && kbps != 1000U) return 0;
    __HAL_RCC_CAN1_CLK_ENABLE();
    diag_can = (CAN_HandleTypeDef){0};
    diag_can.Instance = CAN1;
    /* 42 MHz / (prescaler * 14 TQ): BS1=11, BS2=2, sample=85.7%. */
    diag_can.Init.Prescaler = 3000U / kbps;
    diag_can.Init.Mode = mode;
    diag_can.Init.SyncJumpWidth = CAN_SJW_1TQ;
    diag_can.Init.TimeSeg1 = CAN_BS1_11TQ;
    diag_can.Init.TimeSeg2 = CAN_BS2_2TQ;
    diag_can.Init.TimeTriggeredMode = DISABLE;
    diag_can.Init.AutoBusOff = DISABLE;
    diag_can.Init.AutoWakeUp = DISABLE;
    diag_can.Init.AutoRetransmission = DISABLE;
    diag_can.Init.ReceiveFifoLocked = DISABLE;
    diag_can.Init.TransmitFifoPriority = ENABLE;
    can_open = 1; /* Also clean up when initialization fails. */
    if (HAL_CAN_Init(&diag_can) != HAL_OK) { diag_can_close(); return 0; }
    /* Bench diagnostics listen to all IDs, including user-selected query nodes. */
    CAN_FilterTypeDef filter = {0};
    filter.FilterBank = 0;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14;
    if (wheels_only) {
        /* In 32-bit list mode each bank holds two complete bxCAN identifiers.
         * Each wheel reply has ExtId = node << 8, IDE=1, RTR=0. */
        filter.FilterMode = CAN_FILTERMODE_IDLIST;
        for (uint32_t bank = 0; bank < 2U; ++bank) {
            uint32_t first = ((2U * bank + 1U) << 11) | CAN_ID_EXT;
            uint32_t second = ((2U * bank + 2U) << 11) | CAN_ID_EXT;
            filter.FilterBank = bank;
            filter.FilterIdHigh = first >> 16;
            filter.FilterIdLow = first & 0xFFFFU;
            filter.FilterMaskIdHigh = second >> 16;
            filter.FilterMaskIdLow = second & 0xFFFFU;
            if (HAL_CAN_ConfigFilter(&diag_can, &filter) != HAL_OK) { diag_can_close(); return 0; }
        }
    } else if (HAL_CAN_ConfigFilter(&diag_can, &filter) != HAL_OK) {
        diag_can_close();
        return 0;
    }
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOB, &gpio);
    if (HAL_CAN_Start(&diag_can) != HAL_OK) { diag_can_close(); return 0; }
    return 1;
}

int diag_can_open(uint32_t mode, uint32_t kbps)
{
    return open_can(mode, kbps, 0);
}

int chassis_can_open(uint32_t kbps)
{
    return open_can(CAN_MODE_NORMAL, kbps, 1);
}
