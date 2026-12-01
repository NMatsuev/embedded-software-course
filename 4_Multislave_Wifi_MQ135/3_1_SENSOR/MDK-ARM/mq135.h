#ifndef MQ135_H
#define MQ135_H

#include "main.h"
#include <stdint.h>

/* ---------- Hardware constants: set to match YOUR wiring ---------- */
#define MQ135_VCC_V         5.0f      /* measure sensor VCC with a multimeter and put the real value here   */
#define MQ135_VADC_REF_V    3.3f      /* STM32 VDDA                                                          */
#define MQ135_DIV_RATIO     2.0f      /* (R1+R2)/R2 of the divider AO -> PA0 (2 x 100k = 2.0)                */
#define MQ135_RL_OHM        20000.0f  /* EFFECTIVE load: RL_module || (R1+R2). Bare sensor: your RL (10k..47k)*/

/* ---------- Calibration ---------- */
/* R0 = Rs_corr(clean air) / 3.6. 0 = not calibrated yet -> NH3 is reported as INVALID */
#define MQ135_R0_OHM        38888.9f
#define MQ135_CLEAN_AIR_RATIO 3.6f    /* Rs/R0 in clean air, datasheet Fig.3 (AIR line)                      */

/* No NH3 value is sent during the first N ms after power-up (heater warm-up) */
#define MQ135_WARMUP_MS     10
//(20UL * 60UL * 1000UL)

#define MQ135_SAMPLES       32U

typedef struct {
    uint16_t raw;     /* averaged 12-bit ADC code            */
    float    v_ao;    /* voltage at the module AO pin, V     */
    float    rs;      /* sensor resistance, ohm              */
} mq135_meas_t;

void     MQ135_Init(void);
uint8_t  MQ135_Measure(mq135_meas_t *m);                             /* 1 = ok */
float    MQ135_RsCorr(float rs, float temp_c, float hum_pct);        /* temperature/humidity compensation */
uint16_t MQ135_Nh3Ppm(float rs_corr);                                /* LINK_NH3_INVALID if R0 not set */

#endif
