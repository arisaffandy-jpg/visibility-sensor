#ifndef PULSE_MODE_H
#define PULSE_MODE_H
#include "main.h"
#include "hw_analog.h"
#include <stdint.h>
#include <stdbool.h>

#define PULSE_DMA_FRAMES 600U
#define PULSE_HALF_FRAMES (PULSE_DMA_FRAMES/2U)

typedef struct {
    uint32_t event_id;
    uint32_t start_sample;
    uint32_t end_sample;
    uint32_t width_samples;
    float width_ms;
    float raw_peak;
    float rx_offset;
    float peak;
    float baseline;
    float noise_sigma;
    uint8_t tia_gain_index;
    uint8_t amp_gain_code;
    float tx_reference;
    uint32_t quality_flags;
} PulseEvent;

enum {
    PULSE_Q_CLIPPED_HIGH = 1U<<0,
    PULSE_Q_CLIPPED_LOW  = 1U<<1,
    PULSE_Q_TX_LOW       = 1U<<2,
    PULSE_Q_GAIN_CHANGED = 1U<<3,
    PULSE_Q_BUFFER_OVERRUN = 1U<<4
};

void PulseMode_Init(void);
HAL_StatusTypeDef PulseMode_Start(void);
HAL_StatusTypeDef PulseMode_StartManual(TIA_Gain tia, AMP_Gain amp);
void PulseMode_Stop(void);
bool PulseMode_IsRunning(void);
void PulseMode_ProcessHalfBuffer(const uint32_t *packed, uint16_t frames);
void PulseMode_ProcessFullBuffer(const uint32_t *packed, uint16_t frames);
void PulseMode_PrintStatus(void);
void PulseMode_Service(void);
void PulseMode_SetGainMetadata(uint8_t tia_index, uint8_t amp_code);
#endif
