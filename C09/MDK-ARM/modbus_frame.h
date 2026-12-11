#ifndef MODBUS_FRAME_H
#define MODBUS_FRAME_H

#include <stdint.h>

#define MODBUS_RTU_MAX_FRAME_LEN  256U
#define MODBUS_RTU_MIN_FRAME_LEN  4U
#define MODBUS_BROADCAST_ADDR     0x00U

typedef struct {
    uint8_t  addr;
    uint8_t  pdu[MODBUS_RTU_MAX_FRAME_LEN - 3U]; /* Function code + Data */
    uint16_t pdu_len;
    uint8_t  is_broadcast;
} Modbus_Frame_t;

void Modbus_Frame_Init(uint8_t slave_addr, uint16_t silent_timeout_ms);
void Modbus_Frame_SetSlaveAddr(uint8_t slave_addr);
void Modbus_Frame_OnRxByte(uint8_t byte);
void Modbus_Frame_OnRxBuffer(const uint8_t *buf, uint16_t len);
void Modbus_Frame_TickMs(void);
uint8_t Modbus_Frame_Poll(Modbus_Frame_t *out_frame);

#endif /* MODBUS_FRAME_H */