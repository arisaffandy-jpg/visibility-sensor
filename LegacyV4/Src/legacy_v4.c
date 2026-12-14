#include "legacy_v4.h"
#include "hw_analog.h"
#include "hw_acquisition.h"
#include "legacy_dsp.h"
#include "pulse_mode.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

static uint16_t rx[VS_ADC_N], txref[VS_ADC_N], contam[VS_ADC_N];
static float env[VS_ENV_N], envRaw[VS_ENV_N];
static uint32_t runNumber=0;
static uint8_t lastGainValid=0;
static TIA_Gain lastTiaGain=TIA_220K;
static AMP_Gain lastAmpGain=AMP_X1;

static void uart(const char *s){(void)HAL_UART_Transmit(&huart3,(uint8_t*)s,(uint16_t)strlen(s),HAL_MAX_DELAY);}
static void clipResult(const uint16_t *x,uint8_t *h,uint8_t *l){
    DSP_Clip(x,h,l);
}
static void statusText(const char *name,uint8_t v){
    char b[96]; const char *s=(v==1)?"VALID":(v==2)?"HIGH_CLIP":(v==3)?"LOW_RAIL":(v==4)?"CAPTURE_FAIL":"NOT_TESTED";
    snprintf(b,sizeof(b),"%s=%s\r\n",name,s); uart(b);
}

static bool captureDualDarkOffset(float *rxOffI, float *rxOffQ, float *rxMag,
                                  float *txOffI, float *txOffQ, float *txMag)
{
    HW_SetBackscatterLED(0);
    HW_SetExtinctionLED(0);
    if (!HW_CaptureDual(rx, txref)) return false;

    uint8_t h = 0, l = 0;
    clipResult(rx, &h, &l);
    if (h) return false;

    float ri = 0.0f, rq = 0.0f, ti = 0.0f, tq = 0.0f;
    DSP_LockIn900_IQ(rx, &ri, &rq);
    DSP_LockIn900_IQ(txref, &ti, &tq);
    if (rxOffI) *rxOffI = ri;
    if (rxOffQ) *rxOffQ = rq;
    if (rxMag)  *rxMag  = sqrtf(ri * ri + rq * rq);
    if (txOffI) *txOffI = ti;
    if (txOffQ) *txOffQ = tq;
    if (txMag)  *txMag  = sqrtf(ti * ti + tq * tq);
    return true;
}

void LegacyV4_Init(void)
{
    HW_AnalogInit();
    (void)HW_ADC_Init();
    runNumber=0;
    lastGainValid=0; lastTiaGain=TIA_220K; lastAmpGain=AMP_X1;
}

static LegacyResult runMeasurement(bool useManualGain, TIA_Gain manualTia, AMP_Gain manualAmp)
{
    LegacyResult r; memset(&r,0,sizeof(r)); r.run=++runNumber;
    r.rxContamRaw=r.rxContamOffset=r.rxContam=NAN;
    r.rxFundamentalRaw=r.rxOffset=r.rxFundamental=NAN;
    r.txReferenceRaw=r.txRefOffset=r.txReference=NAN;
    r.txContamRaw=r.txContamOffset=r.txContam=NAN;
    r.envRawMean=r.envRawRms=r.envRawPeak=r.envOffset=NAN;
    r.envMean=r.envRms=r.envSd=r.envPeak=r.envP2P=r.envCrest=r.envSkew=r.envKurt=NAN;
    r.envMaxEventMs=r.envMeanEventMs=NAN;
    char msg[100];
    snprintf(msg,sizeof(msg),"\r\nRun #%lu (%s)\r\n",(unsigned long)r.run,useManualGain?"MANUAL":"AUTO");
    uart(msg);

    /* MODE 1: Calibrate dark lock-in offset before enabling backscatter LED (PC5/ADC1_IN15). */
    float rxContamOffI = 0.0f, rxContamOffQ = 0.0f;
    HW_SetExtinctionLED(0); HW_SetBackscatterLED(0);
    if (HW_CaptureRXContamination(contam)) {
        uint8_t h = 0, l = 0; clipResult(contam, &h, &l);
        if (!h) {
            DSP_LockIn900_IQ(contam, &rxContamOffI, &rxContamOffQ);
            r.rxContamOffset = sqrtf(rxContamOffI * rxContamOffI + rxContamOffQ * rxContamOffQ);
        }
    }

    HW_SetBackscatterLED(1);
    if(HW_CaptureRXContamination(contam)){
        uint8_t h,l; clipResult(contam,&h,&l); r.clipHigh|=h;r.clipLow|=l;
        r.rxContamValid=(uint8_t)(!h&&!l);
        if(r.rxContamValid) DSP_Fundamental900_Pair(contam, rxContamOffI, rxContamOffQ, &r.rxContamRaw, &r.rxContam);
    }
    HW_SetBackscatterLED(0);

    /* MODE 2: Calibrate TX contamination dark offset (PC2/ADC3_IN12) before enabling extinction LED. */
    float txContamOffI = 0.0f, txContamOffQ = 0.0f;
    if (HW_CaptureTXContamination(contam)) {
        uint8_t h = 0, l = 0; clipResult(contam, &h, &l);
        if (!h) {
            DSP_LockIn900_IQ(contam, &txContamOffI, &txContamOffQ);
            r.txContamOffset = sqrtf(txContamOffI * txContamOffI + txContamOffQ * txContamOffQ);
        }
    }

    if (useManualGain) {
        r.tiaGain = (uint8_t)manualTia + 1U;
        r.ampGain = (uint8_t)manualAmp;
        r.gainValid = 1;
        lastGainValid = 1;
        lastTiaGain = manualTia;
        lastAmpGain = manualAmp;
        PulseMode_SetGainMetadata((uint8_t)lastTiaGain, (uint8_t)lastAmpGain);
    } else {
        /* MODE 2: TX extinction LED ON; TIA search (22M / 220K) with amplifier x1. */
        HW_SetExtinctionLED(1);
        (void)HW_SetAmplifier(AMP_X1);
        uint8_t selectedTIA=0, anyCapture=0, allHigh=1;
        for(uint8_t t=0;t<2U;t++){
            (void)HW_SetTIA((TIA_Gain)t);
            if(!HW_CaptureDual(rx,txref)){r.tiaStatus[t]=4;continue;}
            anyCapture=1;
            uint8_t h,l;clipResult(rx,&h,&l); if(!h)allHigh=0;
            r.tiaStatus[t]=h?2:(l?3:1);
            r.clipHigh|=h;r.clipLow|=l;
            if(!h&&!l){selectedTIA=(uint8_t)(t+1U);break;}
        }
        if(!selectedTIA){r.overRange=(uint8_t)(anyCapture&&allHigh);r.gainValid=0;}
        else {
            r.tiaGain=selectedTIA;
            /* Hardware supports through x100 (x1, x10, x100 sweep). */
            const AMP_Gain ampSweep[3]={AMP_X1,AMP_X10,AMP_X100};
            uint8_t ampSelected=0;
            for(uint8_t i=0;i<3U;i++){
                (void)HW_SetAmplifier(ampSweep[i]);
                if(!HW_CaptureDual(rx,txref)){r.ampStatus[i]=4;continue;}
                uint8_t h,l;clipResult(rx,&h,&l);
                r.ampStatus[i]=h?2:(l?3:1);r.clipHigh|=h;r.clipLow|=l;
                if(!h&&!l){ampSelected=(uint8_t)(i+1U);r.ampGain=(uint8_t)ampSweep[i];}
                else if(h)break;
            }
            r.gainValid=(uint8_t)(ampSelected!=0);
            if(!r.gainValid){r.tiaGain=0;r.ampGain=0;}
            else {
                lastGainValid=1;
                lastTiaGain=(TIA_Gain)(r.tiaGain-1U);
                lastAmpGain=(AMP_Gain)r.ampGain;
                PulseMode_SetGainMetadata((uint8_t)lastTiaGain,(uint8_t)lastAmpGain);
            }
        }
    }

    if(r.gainValid){
        float rxOffI = 0.0f, rxOffQ = 0.0f, txOffI = 0.0f, txOffQ = 0.0f;
        (void)HW_SetTIA((TIA_Gain)(r.tiaGain-1U));
        (void)HW_SetAmplifier((AMP_Gain)r.ampGain);
        /* Measure dark lock-in offset at selected gain before turning Extinction LED ON for Mode 2c. */
        (void)captureDualDarkOffset(&rxOffI, &rxOffQ, &r.rxOffset, &txOffI, &txOffQ, &r.txRefOffset);

        HW_SetExtinctionLED(1);
        if(HW_CaptureDual(rx,txref)){
            uint8_t h,l;clipResult(rx,&h,&l);r.clipHigh|=h;r.clipLow|=l;
            r.extinctionValid=(uint8_t)(!h&&!l);
            if(r.extinctionValid){
                DSP_Fundamental900_Pair(rx, rxOffI, rxOffQ, &r.rxFundamentalRaw, &r.rxFundamental);
                DSP_Fundamental900_Pair(txref, txOffI, txOffQ, &r.txReferenceRaw, &r.txReference);
            }
        }
    }

    /* Still Mode 2: TX window contamination PC2/ADC3_IN12 raw + offset + calibrated. */
    if(HW_CaptureTXContamination(contam)){
        uint8_t h,l;clipResult(contam,&h,&l);r.clipHigh|=h;r.clipLow|=l;
        r.txContamValid=(uint8_t)(!h&&!l);
        if(r.txContamValid) DSP_Fundamental900_Pair(contam, txContamOffI, txContamOffQ, &r.txContamRaw, &r.txContam);
    }

    /* MODE 3: Dark lock-in offset before LED ON, then fresh RX/TX capture and 30-point envelope. */
    if(r.gainValid){
        float envOffI = 0.0f, envOffQ = 0.0f;
        (void)HW_SetTIA((TIA_Gain)(r.tiaGain-1U));
        (void)HW_SetAmplifier((AMP_Gain)r.ampGain);
        (void)captureDualDarkOffset(&envOffI, &envOffQ, &r.envOffset, NULL, NULL, NULL);

        HW_SetExtinctionLED(1);
        if(HW_CaptureDual(rx,txref)){
            uint8_t h,l;clipResult(rx,&h,&l);r.clipHigh|=h;r.clipLow|=l;
            r.envelopeValid=(uint8_t)(!h&&!l);
            if(r.envelopeValid){
                float rawSd, rawP2P, rawCrest, rawSkew, rawKurt, rawMaxMs, rawMeanMs;
                uint16_t rawEvents;
                DSP_Envelope900(rx, envRaw);
                DSP_EnvelopeFeatures(envRaw,&r.envRawMean,&r.envRawRms,&rawSd,&r.envRawPeak,
                    &rawP2P,&rawCrest,&rawSkew,&rawKurt,&rawEvents,&rawMaxMs,&rawMeanMs);
                DSP_Envelope900_Calibrated(rx, envOffI, envOffQ, env);
                DSP_EnvelopeFeatures(env,&r.envMean,&r.envRms,&r.envSd,&r.envPeak,
                    &r.envP2P,&r.envCrest,&r.envSkew,&r.envKurt,&r.envEvents,
                    &r.envMaxEventMs,&r.envMeanEventMs);
            }
        }
    }
    HW_SetBackscatterLED(0);HW_SetExtinctionLED(0);
    r.measurementValid=r.extinctionValid;
    r.acquisitionValid=(uint8_t)(r.rxContamValid&&r.txContamValid&&r.extinctionValid&&r.envelopeValid);
    LegacyV4_PrintResult(&r);
    return r;
}

void LegacyV4_PrintResult(const LegacyResult *r)
{
    char b[256];
#define P(fmt,...) do{snprintf(b,sizeof(b),fmt,##__VA_ARGS__);uart(b);}while(0)
    P("run=%lu\r\n",(unsigned long)r->run);
    P("receiver_window_contamination_raw_counts=%.4f\r\n",r->rxContamRaw);
    P("receiver_window_contamination_offset_counts=%.4f\r\n",r->rxContamOffset);
    P("receiver_window_contamination_counts=%.4f\r\n",r->rxContam);
    P("extinction_raw_amp_counts=%.4f\r\n",r->rxFundamentalRaw);
    P("extinction_offset_counts=%.4f\r\n",r->rxOffset);
    P("extinction_fundamental_amp_counts=%.4f\r\n",r->rxFundamental);
    P("transmitter_led_reference_raw_amp_counts=%.4f\r\n",r->txReferenceRaw);
    P("transmitter_led_reference_offset_counts=%.4f\r\n",r->txRefOffset);
    P("transmitter_led_reference_amp_counts=%.4f\r\n",r->txReference);
    P("transmitter_window_contamination_raw_counts=%.4f\r\n",r->txContamRaw);
    P("transmitter_window_contamination_offset_counts=%.4f\r\n",r->txContamOffset);
    P("transmitter_window_contamination_counts=%.4f\r\n",r->txContam);
    P("envelope_raw_mean=%.4f\r\nenvelope_raw_rms=%.4f\r\nenvelope_raw_peak=%.4f\r\n",r->envRawMean,r->envRawRms,r->envRawPeak);
    P("envelope_offset_counts=%.4f\r\n",r->envOffset);
    P("envelope_mean=%.4f\r\nenvelope_rms=%.4f\r\nenvelope_stddev=%.4f\r\n",r->envMean,r->envRms,r->envSd);
    P("envelope_peak=%.4f\r\nenvelope_peak_to_peak=%.4f\r\nenvelope_crest_factor=%.4f\r\n",r->envPeak,r->envP2P,r->envCrest);
    P("envelope_skewness=%.4f\r\nenvelope_kurtosis=%.4f\r\nenvelope_event_count=%u\r\n",r->envSkew,r->envKurt,r->envEvents);
    P("envelope_max_event_ms=%.4f\r\nenvelope_mean_event_ms=%.4f\r\n",r->envMaxEventMs,r->envMeanEventMs);
    P("tia_gain_index=%u\r\ntia_gain_effective_ohm=%.0f\r\n",r->tiaGain, r->tiaGain?HW_TIAOhms((TIA_Gain)(r->tiaGain-1U)):0.0f);
    P("amplifier_gain_enum=%u\r\namplifier_gain_multiplier=%.0f\r\n",r->ampGain,HW_AmplifierMultiplier((AMP_Gain)r->ampGain));
    P("adc_clipped_high=%u\r\nadc_clipped_low=%u\r\nover_range=%u\r\n",r->clipHigh,r->clipLow,r->overRange);
    P("gain_valid=%u\r\nacquisition_valid=%u\r\nmeasurement_valid=%u\r\n",r->gainValid,r->acquisitionValid,r->measurementValid);
    P("receiver_contamination_valid=%u\r\ntransmitter_contamination_valid=%u\r\nextinction_valid=%u\r\nenvelope_valid=%u\r\n",
      r->rxContamValid,r->txContamValid,r->extinctionValid,r->envelopeValid);
    statusText("tia_test_22M",r->tiaStatus[0]);statusText("tia_test_220K",r->tiaStatus[1]);
    statusText("amp_test_x1",r->ampStatus[0]);statusText("amp_test_x10",r->ampStatus[1]);statusText("amp_test_x100",r->ampStatus[2]);
    uart("------------------\r\n");
#undef P
}

bool LegacyV4_GetLastGain(TIA_Gain *tia, AMP_Gain *amp)
{
    if (!lastGainValid) return false;
    if (tia != NULL) *tia = lastTiaGain;
    if (amp != NULL) *amp = lastAmpGain;
    return true;
}

LegacyResult LegacyV4_RunOnce(void)
{
    return runMeasurement(false, TIA_220K, AMP_X1);
}

LegacyResult LegacyV4_RunManual(TIA_Gain tia, AMP_Gain amp)
{
    if (tia > TIA_220K || (unsigned)amp >= 8U || amp == AMP_CODE_110_RESERVED) {
        LegacyResult invalid; memset(&invalid,0,sizeof(invalid));
        uart("TEST_MANUAL=INVALID_GAIN\r\n");
        return invalid;
    }
    return runMeasurement(true, tia, amp);
}
