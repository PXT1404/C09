#ifndef RS485_PHY_H
#define RS485_PHY_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

//gui khung qua UART
/* Ðoi cac macro này cho khop voi cau hình STM32CubeMX cua ban */
extern UART_HandleTypeDef huart2;
#define RS485_UART          (&huart2)
#define RS485_TX_TIMEOUT_MS 100U

void RS485_PHY_Init(void);
void RS485_PHY_SetTxMode(uint8_t enable);
HAL_StatusTypeDef RS485_PHY_Send(const uint8_t *buf, uint16_t len);

#endif /* RS485_PHY_H */