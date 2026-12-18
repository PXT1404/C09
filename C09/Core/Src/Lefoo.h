#ifndef LEFOO_H
#define LEFOO_H

#include <stdint.h>
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LEFOO_HUMI_MIN        0.0f
#define LEFOO_HUMI_MAX        100.0f
#define LEFOO_TEMP_MIN        (-20.0f)
#define LEFOO_TEMP_MAX        60.0f

/* He so loc thong thap EMA (0..1): 0.2 = 20% gia tri moi + 80% gia tri cu */
#define LEFOO_FILTER_ALPHA    0.2f

/* Cau truc chua ket qua tinh toan va loc nhieu o tung lan doc */
typedef struct
{
    float temp_instant;       /* Nhiet do tuc thoi vua doc, chua loc (°C) */
    float humi_instant;       /* Do am tuc thoi vua doc, chua loc (%) */
    float temp_filtered;      /* Nhiet do sau loc EMA (°C) */
    float humi_filtered;      /* Do am sau loc EMA (%) */
    uint8_t read_status;      /* 1 = doc thanh cong, 0 = loi/timeout/sai CRC */
} Lefoo_Result_t;

/* Cau truc luu trang thai noi bo cua bo loc giua cac lan goi ham */
typedef struct
{
    float temp_filtered;      /* Luu nhiet do da loc cua lan truoc */
    float humi_filtered;      /* Luu do am da loc cua lan truoc */
    uint8_t has_first_sample; /* Co danh dau da nhan mau dau tien (0 = chua, 1 = da co) */
} Lefoo_State_t;

void Lefoo_Init(Lefoo_State_t *state);
Lefoo_Result_t Lefoo_Read(UART_HandleTypeDef *huart, Lefoo_State_t *state);

#ifdef __cplusplus
}
#endif

#endif /* LEFOO_H */
