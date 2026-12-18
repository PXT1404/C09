#ifndef MODBUS_REG_MAP_H
#define MODBUS_REG_MAP_H

#include <stdint.h>

#define MODBUS_HOLDING_REG_COUNT  32U
#define MODBUS_MAX_READ_REGS      125U

/* Mã l?i chu?n Modbus Exception */
#define MODBUS_EX_NONE            0x00U
#define MODBUS_EX_ILLEGAL_FUNC    0x01U
#define MODBUS_EX_ILLEGAL_ADDR    0x02U
#define MODBUS_EX_ILLEGAL_VAL     0x03U

void Modbus_Reg_Init(void);
uint8_t Modbus_Reg_ReadHolding(uint16_t start_addr, uint16_t qty, uint16_t *out_vals, uint8_t *ex_code);
uint8_t Modbus_Reg_WriteSingle(uint16_t reg_addr, uint16_t val, uint8_t *ex_code);
uint8_t Modbus_Reg_GetRaw(uint16_t reg_addr, uint16_t *out_val);
uint8_t Modbus_Reg_SetRaw(uint16_t reg_addr, uint16_t val);

#endif /* MODBUS_REG_MAP_H */