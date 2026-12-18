#ifndef A_PRESS_H
#define A_PRESS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* --- Hang so cau hinh phan cung va dai do --- */
#define A_PRESS_VREF              3.3f   /* Dien ap tham chieu ADC STM32F103 (3.3V = gia tri 4095) */
#define A_PRESS_ADC_MAX           4095.0f/* Gia tr toi da cua bo nho ADC 12-bit: (2^12) - 1 = 4095 */

/* Cau phan ap R1 = 20 (noi tin hieu buffer LM358P -> PA1), R2 = 10 (noi PA1 -> GND) */
#define A_PRESS_R1                20.0f
#define A_PRESS_R2                10.0f
/* He so nhan nguoc de khoi phuc dien ap cam bien tu dien ap do tai PA1: (20 + 10) / 10 = 3.0 */
#define A_PRESS_DIV_GAIN          ((A_PRESS_R1 + A_PRESS_R2) / A_PRESS_R2)

/* Dai dien ap OUPUT tu PRESS SENSOR (0V -> 10V) */
#define A_PRESS_SENSOR_V_MIN      0.0f
#define A_PRESS_SENSOR_V_MAX      10.0f

/* Dai dien ap tuong ung (-100 Pa -> +100 Pa, tong bien do = 200 Pa) */
#define A_PRESS_PA_MIN            (-100.0f)
#define A_PRESS_PA_MAX            100.0f

/* He so loc thong thap EMA (0..1): 0.2 nghia la lay 20% gia tri moi + 80% gia tri cho cu de giam giat */
#define A_PRESS_FILTER_ALPHA      0.2f

/* Cau truc chua toan bo ket qua tinh toan o tung lan doc */
typedef struct
{
  uint16_t raw;          /* Gia tri ADC tho 12-bit doc tu thanh ghi ADC (0 - 4095) */
  float adc_volt;        /* Dien ap thuc te do duoc tai PA1 (don vi: Volt, khoang 0 - 3.3V) */
  float sensor_volt;     /* Dien ap OUTPUT cam bien sau khi nhan nguoc he so chia ap (0 - 10V) */
  float pa_instant;      /* Gia tri ap suat tuc thoi vua quy doi tu sensor_volt, chua qua loc (Pa) */
  float pa_filtered;     /* Gia tri ap suat sau bo loc EMA, dung lam ket qua chinh de hien thi/ dieu khien */
} A_Press_Result_t;

/* Cau truc luu trang thái noi bo cua bo loc giua các lan goi hàm */
typedef struct
{
  float filtered_pa;     /* Luu giá tri áp suat dã loc cua lan truoc */
  uint8_t has_first_sample;/* Co danh dau da nhan mau lan dau tien (0 = chua, 1 = dã có) */
} A_Press_State_t;

/* Khoi tao trang thai bo loc truoc khi bat dau loc */
void A_Press_Init(A_Press_State_t *state);

/* Nhan raw_adc (0..4095), tính ra Volt và Pa roi tra ve A_Press_Result_t */
A_Press_Result_t A_Press_Calculate(A_Press_State_t *state, uint16_t raw_adc);

#ifdef __cplusplus
}
#endif

#endif /* A_PRESS_H */