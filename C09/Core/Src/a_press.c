#include "a_press.h"

/* Kep gia tri float vao trong doan [min_val, max_val] de tranh troi so ngoai dai do */
static float Clamp_Float(float value, float min_val, float max_val)
{
  if (value < min_val)
  {
    return min_val; /* Neu nho hon muc min thi tra ve min_val */
  }
  if (value > max_val)
  {
    return max_val; /* Neu lon hon muc max thi tra ve max_val */
  }
  return value;    
}

/* Quy doi tuyen tinh tu dien áp cam bien (0..10V) sang ap suat (-100..+100 Pa) */
static float SensorVolt_To_Pa(float sensor_volt)
{
  /* Kep dien ap cam bien trong 0.0V - 10.0V truoc khi noi suy */
  float clamped_v = Clamp_Float(sensor_volt, A_PRESS_SENSOR_V_MIN, A_PRESS_SENSOR_V_MAX);

  /* Ðo rong dai dien ap (10.0V) và do rong dai ap suat (200.0 Pa) */
  float v_span = A_PRESS_SENSOR_V_MAX - A_PRESS_SENSOR_V_MIN;
  float pa_span = A_PRESS_PA_MAX - A_PRESS_PA_MIN;

  /* Cong thuc: Pa_min + (dien ap / 10V) * 200 Pa*/
  return A_PRESS_PA_MIN + ((clamped_v - A_PRESS_SENSOR_V_MIN) / v_span) * pa_span;
}

/* Reset bo loc ve trang thai ban dau */
void A_Press_Init(A_Press_State_t *state)
{
  if (state == 0)
  {
    return; /* Bao ve an toan neu truyen con tro rong */
  }

  state->filtered_pa = 0.0f;
  state->has_first_sample = 0U; /* Chua co mau nao -> lan doc dai se lay thang gia tri do*/
}

/* Ham chinh cua module: cho nhan raw_adc và tra ve day du cac gia tri: Volt & Pa */
A_Press_Result_t A_Press_Calculate(A_Press_State_t *state, uint16_t raw_adc)
{
  A_Press_Result_t out = {0};

  /* 1. Luu gia tri ADC thô (0 - 4095) */
  out.raw = raw_adc;

  /* 2. Tính dien ap thuc te ta chân PA1: (raw / 4095) * 3.3V */
  out.adc_volt = (((float)raw_adc) * A_PRESS_VREF) / A_PRESS_ADC_MAX;

  /* 3. Khoi phuc dien ap cam bien (0 - 10V)  */
  out.sensor_volt = out.adc_volt * A_PRESS_DIV_GAIN;

  /* 4. Quy doi dien ap cam bien sang ap suat tuc thoi (Pa) */
  out.pa_instant = SensorVolt_To_Pa(out.sensor_volt);

  /* Neu khong dung bo loc trang thai thi tra ve gia tr tuc thoi */
  if (state == 0)
  {
    out.pa_filtered = out.pa_instant;
    return out;
  }

  /* 5. Loc thong thap EMA: mau dau gan truc tiep de khong bi tre tu 0 Pa */
  if (state->has_first_sample == 0U)
  {
    state->filtered_pa = out.pa_instant;
    state->has_first_sample = 1U;
  }
  else
  {
    /* Cac mau tiep theo lam lan luot theo EMA */
    state->filtered_pa = (A_PRESS_FILTER_ALPHA * out.pa_instant) +
                         ((1.0f - A_PRESS_FILTER_ALPHA) * state->filtered_pa);
  }

  /* Gan gia tri ap suat da doc vao ket qua tra ve  */
  out.pa_filtered = state->filtered_pa;
  return out;
}