#ifndef HW_ANALOG_H
#define HW_ANALOG_H
#include "main.h"
#include <stdint.h>

typedef enum { TIA_1G=0, TIA_10M, TIA_100K } TIA_Gain;
typedef enum {
    AMP_X1=0, AMP_X2, AMP_X5, AMP_X10, AMP_X20, AMP_X50,
    AMP_CODE_110_RESERVED, AMP_X100
} AMP_Gain;

void HW_AnalogInit(void);
HAL_StatusTypeDef HW_SetTIA(TIA_Gain gain);
HAL_StatusTypeDef HW_SetAmplifier(AMP_Gain gain);
void HW_SetBackscatterLED(uint8_t on);
void HW_SetExtinctionLED(uint8_t on);
float HW_TIAOhms(TIA_Gain gain);
float HW_AmplifierMultiplier(AMP_Gain gain);

#endif
