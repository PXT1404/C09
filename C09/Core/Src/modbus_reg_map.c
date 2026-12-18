#include "modbus_reg_map.h"
#include <string.h>

static uint16_t s_holding_regs[MODBUS_HOLDING_REG_COUNT];

void Modbus_Reg_Init(void) {
    memset(s_holding_regs, 0, sizeof(s_holding_regs));
    /* Giá tr? kh?i t?o m?u cho thanh ghi 0..2 */
    s_holding_regs[0] = 100U;
    s_holding_regs[1] = 26U;
    s_holding_regs[2] = 0U;
}

uint8_t Modbus_Reg_ReadHolding(uint16_t start_addr, uint16_t qty, uint16_t *out_vals, uint8_t *ex_code) {
    if ((qty == 0U) || (qty > MODBUS_MAX_READ_REGS)) {
        if (ex_code != NULL) {
            *ex_code = MODBUS_EX_ILLEGAL_VAL;
        }
        return 0U;
    }

    if (((uint32_t)start_addr + (uint32_t)qty) > MODBUS_HOLDING_REG_COUNT) {
        if (ex_code != NULL) {
            *ex_code = MODBUS_EX_ILLEGAL_ADDR;
        }
        return 0U;
    }

    if (out_vals == NULL) {
        if (ex_code != NULL) {
            *ex_code = MODBUS_EX_ILLEGAL_VAL;
        }
        return 0U;
    }

    for (uint16_t i = 0U; i < qty; i++) {
        out_vals[i] = s_holding_regs[start_addr + i];
    }

    if (ex_code != NULL) {
        *ex_code = MODBUS_EX_NONE;
    }
    return 1U;
}

uint8_t Modbus_Reg_WriteSingle(uint16_t reg_addr, uint16_t val, uint8_t *ex_code) {
    if (reg_addr >= MODBUS_HOLDING_REG_COUNT) {
        if (ex_code != NULL) {
            *ex_code = MODBUS_EX_ILLEGAL_ADDR;
        }
        return 0U;
    }

    /* Ví d? ki?m tra gi?i h?n giá tr? h?p l? cho thanh ghi c?u hình (reg 0 <= 1000) */
    if ((reg_addr == 0U) && (val > 1000U)) {
        if (ex_code != NULL) {
            *ex_code = MODBUS_EX_ILLEGAL_VAL;
        }
        return 0U;
    }

    s_holding_regs[reg_addr] = val;

    if (ex_code != NULL) {
        *ex_code = MODBUS_EX_NONE;
    }
    return 1U;
}

uint8_t Modbus_Reg_GetRaw(uint16_t reg_addr, uint16_t *out_val) {
    if ((reg_addr >= MODBUS_HOLDING_REG_COUNT) || (out_val == NULL)) {
        return 0U;
    }
    *out_val = s_holding_regs[reg_addr];
    return 1U;
}

uint8_t Modbus_Reg_SetRaw(uint16_t reg_addr, uint16_t val) {
    if (reg_addr >= MODBUS_HOLDING_REG_COUNT) {
        return 0U;
    }
    s_holding_regs[reg_addr] = val;
    return 1U;
}