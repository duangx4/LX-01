#ifndef DIAG_BOARD_H
#define DIAG_BOARD_H
#include "stm32f4xx_hal.h"
#include <stddef.h>
extern CAN_HandleTypeDef diag_can;
extern UART_HandleTypeDef diag_uart;
int diag_board_init(int print_banner);
int diag_can_open(uint32_t mode, uint32_t kbps);
int chassis_can_open(uint32_t kbps);
void diag_can_close(void);
void diag_log(const char *format, ...);
#endif
