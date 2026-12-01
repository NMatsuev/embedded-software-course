#include "mq135.h"
#include "link_proto.h"
#include <math.h>

extern ADC_HandleTypeDef hadc1;   /* created by CubeMX (ADC1, IN0 = PA0) */

void MQ135_Init(void)
{
    HAL_ADCEx_Calibration_Start(&hadc1);
}

static uint8_t adc_once(uint16_t *out)
{
    if (HAL_ADC_Start(&hadc1) != HAL_OK) return 0;
    if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK) {
        HAL_ADC_Stop(&hadc1);
        return 0;
    }
    *out = (uint16_t)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return 1;
}

uint8_t MQ135_Measure(mq135_meas_t *m)
{
    uint32_t sum = 0;
    uint32_t ok = 0;

    for (uint32_t i = 0; i < MQ135_SAMPLES; i++) {
        uint16_t v;
        if (adc_once(&v)) { sum += v; ok++; }
        HAL_Delay(2);
    }
    if (ok < MQ135_SAMPLES / 2U) return 0;

    m->raw  = (uint16_t)(sum / ok);
    m->v_ao = ((float)m->raw * MQ135_VADC_REF_V / 4095.0f) * MQ135_DIV_RATIO;

    /* sensor disconnected / shorted */
    if (m->v_ao < 0.02f || m->v_ao > MQ135_VCC_V - 0.02f) return 0;

    /* Vout = Vcc * RL / (Rs + RL)  =>  Rs = RL * (Vcc - Vout) / Vout */
    m->rs = MQ135_RL_OHM * (MQ135_VCC_V - m->v_ao) / m->v_ao;
    return 1;
}

/* Datasheet Fig.4 (read off the graph by eye, so approximate):
   Rs/Ro at 100 ppm NH3 versus temperature, for 33 %RH and 85 %RH. */
#define K_N 4
static const float k_t[K_N]    = { -10.0f,  5.0f, 20.0f, 50.0f };
static const float k_h33[K_N]  = {  1.70f, 1.30f, 1.00f, 0.92f };
static const float k_h85[K_N]  = {  1.52f, 1.15f, 0.93f, 0.82f };

static float interp(const float *y, float t)
{
    if (t <= k_t[0])       return y[0];
    if (t >= k_t[K_N - 1]) return y[K_N - 1];
    for (int i = 0; i < K_N - 1; i++) {
        if (t <= k_t[i + 1]) {
            float a = (t - k_t[i]) / (k_t[i + 1] - k_t[i]);
            return y[i] + a * (y[i + 1] - y[i]);
        }
    }
    return 1.0f;
}

float MQ135_RsCorr(float rs, float temp_c, float hum_pct)
{
    if (hum_pct < 33.0f) hum_pct = 33.0f;
    if (hum_pct > 85.0f) hum_pct = 85.0f;
    float w = (hum_pct - 33.0f) / (85.0f - 33.0f);
    float k = interp(k_h33, temp_c) * (1.0f - w) + interp(k_h85, temp_c) * w;
    return rs / k;               /* resistance as it would be at 20 C / 33 %RH */
}

uint16_t MQ135_Nh3Ppm(float rs_corr)
{
    if (MQ135_R0_OHM <= 0.0f || rs_corr <= 0.0f) return LINK_NH3_INVALID;

    /* Fig.3, NH3 curve is ~straight on log-log: Rs/R0 = (ppm/100)^(-0.4)
       =>  ppm = 100 * (Rs/R0)^(-2.5) */
    float ppm = 100.0f * powf(rs_corr / MQ135_R0_OHM, -2.5f);
    if (ppm > 1000.0f) ppm = 1000.0f;
    return (uint16_t)(ppm + 0.5f);
}
