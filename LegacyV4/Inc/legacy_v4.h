#ifndef LEGACY_V4_H
#define LEGACY_V4_H
#include "main.h"
#include "hw_analog.h"
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint32_t run;
    float rxContamRaw, rxContamOffset, rxContam;
    float rxFundamentalRaw, rxOffset, rxFundamental;
    float txReferenceRaw, txRefOffset, txReference;
    float txContamRaw, txContamOffset, txContam;
    float envRawMean, envRawRms, envRawPeak, envOffset;
    float envMean, envRms, envSd, envPeak, envP2P, envCrest, envSkew, envKurt;
    uint16_t envEvents;
    float envMaxEventMs, envMeanEventMs;
    uint8_t tiaGain, ampGain;
    uint8_t tiaStatus[2], ampStatus[3];
    uint8_t clipHigh, clipLow, overRange, gainValid, acquisitionValid;
    uint8_t measurementValid, rxContamValid, txContamValid, extinctionValid, envelopeValid;
} LegacyResult;

void LegacyV4_Init(void);
LegacyResult LegacyV4_RunOnce(void);
LegacyResult LegacyV4_RunManual(TIA_Gain tia, AMP_Gain amp);
void LegacyV4_PrintResult(const LegacyResult *r);
bool LegacyV4_GetLastGain(TIA_Gain *tia, AMP_Gain *amp);
#endif
