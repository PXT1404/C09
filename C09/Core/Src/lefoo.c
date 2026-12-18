#include "Lefoo.h"
#include "modbus_crc.h"
#include <stddef.h>

static float Clamp_Float(float value, float min_val, float max_val)
{
    if (value < min_val)
    {
        return min_val;
    }
    if (value > max_val)
    {
        return max_val;
    }
    return value;
}

void Lefoo_Init(Lefoo_State_t *state)
{
    if (state == NULL)
    {
        return;
    }

    state->temp_filtered = 0.0f;
    state->humi_filtered = 0.0f;
    state->has_first_sample = 0U;
}

Lefoo_Result_t Lefoo_Read(UART_HandleTypeDef *huart, Lefoo_State_t *state)
{
    Lefoo_Result_t res = {0};
    uint8_t rx_buf[9] = {0};

    /* Gui lenh doc Slave ID 1, Function 0x03, tu thanh ghi 0x0001, so luong 2 (nhiet do + do am) */
    uint8_t tx_req[8] = {0x01U, 0x03U, 0x00U, 0x01U, 0x00U, 0x02U, 0x95U, 0xCBU};
    HAL_UART_Transmit(huart, tx_req, 8U, 100U);

    if (HAL_UART_Receive(huart, rx_buf, 9U, 80U) == HAL_OK)
    {
        if (rx_buf[0] == 0x01U && rx_buf[1] == 0x03U && rx_buf[2] == 0x04U &&
            Modbus_CRC16_Check(rx_buf, 9U) == 1U)
        {
            int16_t raw_temp = (int16_t)(((uint16_t)rx_buf[3] << 8U) | rx_buf[4]);
            uint16_t raw_humi = (uint16_t)(((uint16_t)rx_buf[5] << 8U) | rx_buf[6]);

            /* 1. Gia tri tuc thoi da kep trong dai do */
            res.temp_instant = Clamp_Float((float)raw_temp / 10.0f, LEFOO_TEMP_MIN, LEFOO_TEMP_MAX);
            res.humi_instant = Clamp_Float((float)raw_humi / 10.0f, LEFOO_HUMI_MIN, LEFOO_HUMI_MAX);
            res.read_status = 1U;

            /* 2. Neu khong truyen state thi tra thang gia tri tuc thoi */
            if (state == NULL)
            {
                res.temp_filtered = res.temp_instant;
                res.humi_filtered = res.humi_instant;
                return res;
            }

            /* 3. Loc thong thap EMA: mau dau gan truc tiep de khong bi tre tu 0 */
            if (state->has_first_sample == 0U)
            {
                state->temp_filtered = res.temp_instant;
                state->humi_filtered = res.humi_instant;
                state->has_first_sample = 1U;
            }
            else
            {
                state->temp_filtered = (LEFOO_FILTER_ALPHA * res.temp_instant) +
                                       ((1.0f - LEFOO_FILTER_ALPHA) * state->temp_filtered);
                state->humi_filtered = (LEFOO_FILTER_ALPHA * res.humi_instant) +
                                       ((1.0f - LEFOO_FILTER_ALPHA) * state->humi_filtered);
            }

            res.temp_filtered = state->temp_filtered;
            res.humi_filtered = state->humi_filtered;
            return res;
        }
    }

    /* Neu doc loi/timeout/sai CRC: giu nguyen gia tri da loc gan nhat (neu da co mau) */
    if (state != NULL && state->has_first_sample == 1U)
    {
        res.temp_filtered = state->temp_filtered;
        res.humi_filtered = state->humi_filtered;
    }

    return res;
}
