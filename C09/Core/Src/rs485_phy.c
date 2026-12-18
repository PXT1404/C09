#include "rs485_phy.h"

void RS485_PHY_Init(void) {
}

void RS485_PHY_SetTxMode(uint8_t enable) {
	(void)enable;
}

HAL_StatusTypeDef RS485_PHY_Send(const uint8_t *buf, uint16_t len) {
    if ((buf == NULL) || (len == 0U)) {
        return HAL_ERROR;
    }

    return HAL_UART_Transmit(RS485_UART, (uint8_t *)buf, len, RS485_TX_TIMEOUT_MS);
}