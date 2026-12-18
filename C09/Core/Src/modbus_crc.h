#ifndef MODBUS_CRC_H
#define MODBUS_CRC_H

#include <stdint.h>

uint16_t Modbus_CRC16(const uint8_t *buf, uint16_t len);
uint8_t Modbus_CRC16_Check(const uint8_t *frame, uint16_t total_len);

#endif /* MODBUS_CRC_H */