#include "modbus_crc.h"
#include <stddef.h>
#include <stdint.h>

// Tinh gia tri crc trong modbus rtu
uint16_t Modbus_CRC16(const uint8_t *buf, uint16_t len) {
    uint16_t crc = 0xFFFFU;

    if (buf == NULL) {
        return 0U;
    }

    for (uint16_t pos = 0U; pos < len; pos++) {
        crc ^= (uint16_t)buf[pos];
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            if ((crc & 0x0001U) != 0U) {
                crc = (crc >> 1U) ^ 0xA001U;
            } else {
                crc >>= 1U;
            }
        }
    }
    return crc;
}

// Kiem tra gia tri crc cua tin nhan duoc
uint8_t Modbus_CRC16_Check( const uint8_t *frame, uint16_t total_len) {
	uint16_t crc_calc;
	uint16_t crc_recv;
	
	// Kiem tra kich thuoc 
	if(frame == NULL || total_len < 4U) {
		return 0U;
	}
	
	
	// So sanh ket qua tu tinh voi crc tin co
	crc_calc = Modbus_CRC16(frame, (uint16_t)(total_len -2U));
	crc_recv = (uint16_t)frame[total_len - 2U] |
						((uint16_t)frame[total_len - 1U] << 8U);
	
	return (crc_calc == crc_recv) ? 1U : 0U;
}