#include "legacy_v4.h"
#include "hw_analog.h"
#include "hw_acquisition.h"
#include "legacy_dsp.h"
#include "pulse_mode.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

#define TEST1_N 60U
#define TEST2_INTERVAL_MS 10000U
static uint16_t rx[VS_ADC_N], txref[VS_ADC_N], contam[VS_ADC_N];
static float env[VS_ENV_N];
static LegacyResult test1[TEST1_N];
static uint8_t test1Count=0, test2Active=0;
static uint32_t runNumber=0,nextTest2=0;
static uint8_t lastGainValid=0;
static TIA_Gain lastTiaGain=TIA_100K;
static AMP_Gain lastAmpGain=AMP_X1;

static void uart(const char *s){(void)HAL_UART_Transmit(&huart3,(uint8_t*)s,(uint16_t)strlen(s),HAL_MAX_DELAY);}
static void clipResult(const uint16_t *x,uint8_t *h,uint8_t *l){
    DSP_Clip(x,h,l);
}
static void statusText(const char *name,uint8_t v){
    char b[96]; const char *s=(v==1)?"VALID":(v==2)?"HIGH_CLIP":(v==3)?"LOW_RAIL":(v==4)?"CAPTURE_FAIL":"NOT_TESTED";
    snprintf(b,sizeof(b),"%s=%s\r\n",name,s); uart(b);
}

void LegacyV4_Init(void)
{
    HW_AnalogInit();
    (void)HW_ADC_Init();
    test1Count=0; test2Active=0; runNumber=0;
    lastGainValid=0; lastTiaGain=TIA_100K; lastAmpGain=AMP_X1;
}

LegacyResult LegacyV4_RunOnce(void)
{
    LegacyResult r; memset(&r,0,sizeof(r)); r.run=++runNumber;
    r.rxContam=r.rxFundamental=r.txReference=r.txContam=NAN;
    r.envMean=r.envRms=r.envSd=r.envPeak=r.envP2P=r.envCrest=r.envSkew=r.envKurt=NAN;
    r.envMaxEventMs=r.envMeanEventMs=NAN;
    char msg[100]; snprintf(msg,sizeof(msg),"\r\nRun #%lu\r\n",(unsigned long)r.run); uart(msg);

    /* MODE 1: RX lens contamination, backscatter LED, PC5/ADC1_IN15 only. */
    HW_SetExtinctionLED(0); HW_SetBackscatterLED(1);
    if(HW_CaptureRXContamination(contam)){
        uint8_t h,l; clipResult(contam,&h,&l); r.clipHigh|=h;r.clipLow|=l;
        r.rxContamValid=(uint8_t)(!h&&!l);
        if(r.rxContamValid)r.rxContam=DSP_Fundamental900(contam);
    }
    HW_SetBackscatterLED(0);

    /* MODE 2: TX extinction LED ON; TIA search with amplifier x1. */
    HW_SetExtinctionLED(1);
    (void)HW_SetAmplifier(AMP_X1);
    uint8_t selectedTIA=0, anyCapture=0, allHigh=1;
    for(uint8_t t=0;t<3;t++){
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
        /* Hardware supports through x100. Legacy requested x1,x10,x100,x1000.
           x1000 is unavailable; do not synthesize it. */
        const AMP_Gain ampSweep[3]={AMP_X1,AMP_X10,AMP_X100}; /* unique x10 only: 001 */
        uint8_t ampSelected=0;
        for(uint8_t i=0;i<3;i++){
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

    if(r.gainValid){
        (void)HW_SetTIA((TIA_Gain)(r.tiaGain-1U));
        (void)HW_SetAmplifier((AMP_Gain)r.ampGain);
        if(HW_CaptureDual(rx,txref)){
            uint8_t h,l;clipResult(rx,&h,&l);r.clipHigh|=h;r.clipLow|=l;
            r.extinctionValid=(uint8_t)(!h&&!l);
            if(r.extinctionValid){
                r.rxFundamental=DSP_Fundamental900(rx);
                r.txReference=DSP_Fundamental900(txref);
            }
        }
    }

    /* Still Mode 2: TX window contamination PC2/ADC3_IN12. */
    if(HW_CaptureTXContamination(contam)){
        uint8_t h,l;clipResult(contam,&h,&l);r.clipHigh|=h;r.clipLow|=l;
        r.txContamValid=(uint8_t)(!h&&!l);
        if(r.txContamValid)r.txContam=DSP_Fundamental900(contam);
    }

    /* MODE 3: final fresh RX/TX capture and original 30-point envelope. */
    if(r.gainValid){
        (void)HW_SetTIA((TIA_Gain)(r.tiaGain-1U));
        (void)HW_SetAmplifier((AMP_Gain)r.ampGain);
        if(HW_CaptureDual(rx,txref)){
            uint8_t h,l;clipResult(rx,&h,&l);r.clipHigh|=h;r.clipLow|=l;
            r.envelopeValid=(uint8_t)(!h&&!l);
            if(r.envelopeValid){
                DSP_Envelope900(rx,env);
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
    P("receiver_window_contamination_counts=%.4f\r\n",r->rxContam);
    P("extinction_fundamental_amp_counts=%.4f\r\n",r->rxFundamental);
    P("transmitter_led_reference_amp_counts=%.4f\r\n",r->txReference);
    P("transmitter_window_contamination_counts=%.4f\r\n",r->txContam);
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
    statusText("tia_test_1G",r->tiaStatus[0]);statusText("tia_test_10M",r->tiaStatus[1]);statusText("tia_test_100K",r->tiaStatus[2]);
    statusText("amp_test_x1",r->ampStatus[0]);statusText("amp_test_x10",r->ampStatus[1]);statusText("amp_test_x100",r->ampStatus[2]);
    uart("------------------\r\n");
#undef P
}

void LegacyV4_Test1(void)
{
    if(test2Active){uart("TEST2 active; send STOP first.\r\n");return;}
    test1Count=0;uart("TEST1 start: 60 cycles; data stored in RAM.\r\n");
    for(uint8_t i=0;i<TEST1_N;i++){
        test1[test1Count++]=LegacyV4_RunOnce();
        char b[48];snprintf(b,sizeof(b),"TEST1 progress %u/60\r\n",i+1);uart(b);
    }
    uart("TEST1 complete. Send DUMP1 for CSV.\r\n");
}
void LegacyV4_DumpTest1(void)
{
    if(!test1Count){uart("Belum ada data TEST1.\r\n");return;}
    uart("run,rx_contam,rx_fundamental,tx_reference,tx_contam,env_mean,env_rms,env_sd,env_peak,env_p2p,env_crest,env_skew,env_kurt,events,max_event_ms,mean_event_ms,tia_gain,amp_gain,valid\r\n");
    char b[320];
    for(uint8_t i=0;i<test1Count;i++){
        LegacyResult *r=&test1[i];
        snprintf(b,sizeof(b),"%lu,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%u,%.4f,%.4f,%u,%u,%u\r\n",
        (unsigned long)r->run,r->rxContam,r->rxFundamental,r->txReference,r->txContam,
        r->envMean,r->envRms,r->envSd,r->envPeak,r->envP2P,r->envCrest,r->envSkew,r->envKurt,
        r->envEvents,r->envMaxEventMs,r->envMeanEventMs,r->tiaGain,r->ampGain,r->acquisitionValid);
        uart(b);
    }
    uart("CSV_END\r\n");
}
void LegacyV4_StartTest2(void){if(test2Active){uart("TEST2 already active.\r\n");return;}test2Active=1;nextTest2=HAL_GetTick();uart("TEST2 started. STOP stops after current cycle.\r\n");}
void LegacyV4_StopTest2(void){if(!test2Active){uart("TEST2 not active.\r\n");return;}test2Active=0;uart("TEST2 stopped.\r\n");}
void LegacyV4_ServiceTest2(void)
{
    if(test2Active && (int32_t)(HAL_GetTick()-nextTest2)>=0){
        (void)LegacyV4_RunOnce();nextTest2=HAL_GetTick()+TEST2_INTERVAL_MS;
    }
}
bool LegacyV4_GetLastGain(TIA_Gain *tia, AMP_Gain *amp)
{
    if (!lastGainValid) return false;
    if (tia != NULL) *tia = lastTiaGain;
    if (amp != NULL) *amp = lastAmpGain;
    return true;
}
