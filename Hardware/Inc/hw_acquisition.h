#ifndef HW_ACQUISITION_H
#define HW_ACQUISITION_H
#include "main.h"
#include <stdbool.h>
#include <stdint.h>

bool HW_ADC_Init(void);
bool HW_CaptureDual(uint16_t *rx, uint16_t *txref);
bool HW_CaptureRXContamination(uint16_t *out);
bool HW_CaptureTXContamination(uint16_t *out);
void HW_SamplingTimerStart(void);
void HW_SamplingTimerStop(void);
void HW_Acquisition_DMAComplete(void);
#endif
