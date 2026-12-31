/* Bench only: DAP on USART2, M7 on UART5. No Pi, CAN or unsolicited bytes. */
#include "stm32f4xx_hal.h"

typedef struct {
    uint32_t ready, to_motor, to_host, host_error, motor_error;
} BridgeStats;

/* Inspect via SWD, never mix diagnostics into the binary DMTool stream. */
volatile BridgeStats m7_stats;

void SysTick_Handler(void) { HAL_IncTick(); }

static int start_clock(void)
{
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    RCC_OscInitTypeDef osc = {0};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 8;
    osc.PLL.PLLN = 332;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) return 0;
    /* 8 MHz HSE, 166 MHz core, APB1 / 45 = 922222 baud (+0.068%). */
    RCC_ClkInitTypeDef clk = {0};
    clk.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV4;
    clk.APB2CLKDivider = RCC_HCLK_DIV2;
    return HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) == HAL_OK &&
           HAL_RCC_GetPCLK1Freq() == 41500000U;
}

static void enable_port(USART_TypeDef *port)
{
    port->BRR = 45U;
    port->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_TE;
}

static void relay(USART_TypeDef *src, USART_TypeDef *dst,
                  volatile uint32_t *count, volatile uint32_t *errors)
{
    uint32_t status = src->SR;
    const uint32_t faults = USART_SR_FE | USART_SR_NE | USART_SR_PE | USART_SR_ORE;
    if (status & faults) {
        (void)src->DR;
        ++*errors;
        /* Stop on a damaged stream instead of joining partial commands. */
        m7_stats.ready = 0;
        for (;;) __WFI();
    }
    if ((status & USART_SR_RXNE) && (dst->SR & USART_SR_TXE)) {
        dst->DR = src->DR & 0xffU;
        ++*count;
    }
}

int main(void)
{
    HAL_Init();
    if (!start_clock()) for (;;) __WFI();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_UART5_CLK_ENABLE();
    enable_port(USART2);
    enable_port(UART5);
    GPIO_InitTypeDef pin = {0};
    pin.Mode = GPIO_MODE_AF_PP;
    pin.Speed = GPIO_SPEED_FREQ_HIGH;
    pin.Pull = GPIO_PULLUP;
    pin.Alternate = GPIO_AF7_USART2;
    pin.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    HAL_GPIO_Init(GPIOA, &pin);
    pin.Alternate = GPIO_AF8_UART5;
    pin.Pin = GPIO_PIN_12;
    HAL_GPIO_Init(GPIOC, &pin);
    pin.Pin = GPIO_PIN_2;
    HAL_GPIO_Init(GPIOD, &pin);
    m7_stats.ready = 1;
    for (;;) {
        relay(USART2, UART5, &m7_stats.to_motor, &m7_stats.host_error);
        relay(UART5, USART2, &m7_stats.to_host, &m7_stats.motor_error);
    }
}
