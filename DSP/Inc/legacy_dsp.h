#ifndef LEGACY_DSP_H
#define LEGACY_DSP_H
#include <stdint.h>
#define VS_ADC_N 600U
#define VS_ENV_N 30U
void DSP_LockIn900_IQ(const uint16_t *x, float *outI, float *outQ);
float DSP_Fundamental900(const uint16_t *x);
float DSP_Fundamental900_Calibrated(const uint16_t *x, float offI, float offQ);
void DSP_Fundamental900_Pair(const uint16_t *x, float offI, float offQ, float *outRaw, float *outCal);
void DSP_Envelope900(const uint16_t *x, float *env);
void DSP_Envelope900_Calibrated(const uint16_t *x, float offI, float offQ, float *env);
void DSP_EnvelopeFeatures(const float *env, float *mean, float *rms,
    float *sd, float *peak, float *p2p, float *crest, float *skew,
    float *kurt, uint16_t *events, float *maxEventMs, float *meanEventMs);
void DSP_Clip(const uint16_t *x, uint8_t *high, uint8_t *low);
#endif
