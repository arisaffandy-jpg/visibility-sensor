#ifndef LEGACY_DSP_H
#define LEGACY_DSP_H
#include <stdint.h>
#define VS_ADC_N 600U
#define VS_ENV_N 30U
float DSP_Fundamental900(const uint16_t *x);
void DSP_Envelope900(const uint16_t *x, float *env);
void DSP_EnvelopeFeatures(const float *env, float *mean, float *rms,
    float *sd, float *peak, float *p2p, float *crest, float *skew,
    float *kurt, uint16_t *events, float *maxEventMs, float *meanEventMs);
void DSP_Clip(const uint16_t *x, uint8_t *high, uint8_t *low);
#endif
