#ifndef LEGACY_V4_H
#define LEGACY_V4_H
#include "main.h"
#include "hw_analog.h"
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint32_t run;
    float rxContam, rxFundamental, txReference, txContam;
    float envMean, envRms, envSd, envPeak, envP2P, envCrest, envSkew, envKurt;
    uint16_t envEvents;
    float envMaxEventMs, envMeanEventMs;
    uint8_t tiaGain, ampGain;
    uint8_t tiaStatus[3], ampStatus[3];
    uint8_t clipHigh, clipLow, overRange, gainValid, acquisitionValid;
    uint8_t measurementValid, rxContamValid, txContamValid, extinctionValid, envelopeValid;
} LegacyResult;

void LegacyV4_Init(void);
LegacyResult LegacyV4_RunOnce(void);
void LegacyV4_PrintResult(const LegacyResult *r);
void LegacyV4_DumpTest1(void);
void LegacyV4_Test1(void);
void LegacyV4_StartTest2(void);
void LegacyV4_StopTest2(void);
void LegacyV4_ServiceTest2(void);
bool LegacyV4_GetLastGain(TIA_Gain *tia, AMP_Gain *amp);
#endif
