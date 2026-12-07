#include "pulse_mode.h"
#include "hw_analog.h"
#include "hw_acquisition.h"
#include "legacy_v4.h"
#include "legacy_dsp.h"
#include "usart.h"
#include "tim.h"
#include "adc.h"
#include "dma.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/*
 * Pulse mode is a separate continuous acquisition mode.
 * ADC1 lower halfword = RX; ADC2 upper halfword = TX reference.
 * I/Q uses coherent 900-Hz reference, 20 samples/carrier cycle.
 *
 * Filter design parameters are deliberately explicit configuration constants.
 * They are initial values for bench evaluation, not calibrated sensor thresholds.
 */
#define FS_HZ                   18000.0f
#define CARRIER_HZ                900.0f
#define SAMPLES_PER_CYCLE          20U
#define WARMUP_SAMPLES            (3U * SAMPLES_PER_CYCLE)
#define IIR_ALPHA                0.10f
#define BASELINE_ALPHA           0.002f
#define NOISE_ALPHA              0.002f
#define START_SIGMA               5.0f
#define RELEASE_SIGMA             2.5f
#define MIN_EVENT_SAMPLES          2U
#define ADC_CLIP_HIGH            4000U
#define ADC_CLIP_LOW               20U
#define CLIP_STEPDOWN_THRESHOLD     3U
#define TX_REFERENCE_MIN           1.0f
#define TWO_PI_F 6.2831853071795864769f

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern TIM_HandleTypeDef htim8;
extern void HW_Acquisition_DMAComplete(void);

static volatile uint8_t running=0;
static volatile uint8_t halfReady=0, fullReady=0;
static volatile uint32_t overruns=0;
static volatile uint32_t isrPendingFlags=0;
static uint32_t dmaBuffer[PULSE_DMA_FRAMES];
static float iState=0.0f,qState=0.0f;
static float dcBase=0.0f, envBase=0.0f, noise=1.0f, envLP=0.0f;
static uint8_t envelopeInitialized=0;
static uint32_t sampleCounter=0,eventCounter=0;
static uint8_t inEvent=0;
static uint32_t eventStart=0,eventLength=0,eventFlags=0,pendingFlags=0;
static float eventPeak=0.0f,eventBase=0.0f,eventNoise=0.0f;
static float txRefLP=0.0f;
static uint8_t tiaMeta=0,ampMeta=0;
static TIA_Gain currentTia=TIA_100K;
static AMP_Gain currentAmp=AMP_X1;
static uint16_t blockClipHigh=0, blockClipLow=0;
static uint8_t initialized=0;

static void tx(const char *s) {
    (void)HAL_UART_Transmit(&huart3,(uint8_t*)s,(uint16_t)strlen(s),100);
}

static bool setDmaMode(uint32_t mode)
{
    DMA_HandleTypeDef *d = hadc1.DMA_Handle;
    if (d == NULL) return false;
    if (HAL_DMA_GetState(d) != HAL_DMA_STATE_READY) {
        if (HAL_DMA_Abort(d) != HAL_OK) return false;
    }
    if (HAL_DMA_DeInit(d) != HAL_OK) return false;
    d->Init.Mode = mode;
    return HAL_DMA_Init(d) == HAL_OK;
}

static void resetFilterState(void)
{
    iState=0.0f; qState=0.0f;
    dcBase=0.0f; envBase=0.0f; noise=1.0f; envLP=0.0f; txRefLP=0.0f;
    envelopeInitialized=0;
    inEvent=0; eventLength=0; eventFlags=0;
    sampleCounter=0;
}

static bool findFallbackGain(TIA_Gain *outTia, AMP_Gain *outAmp)
{
    static uint16_t probeRx[VS_ADC_N];
    static uint16_t probeTx[VS_ADC_N];
    TIA_Gain selectedTia = TIA_100K;
    AMP_Gain selectedAmp = AMP_X1;
    uint8_t tiaFound = 0;

    (void)HW_SetAmplifier(AMP_X1);
    for (uint8_t t = 0; t < 3U; t++) {
        (void)HW_SetTIA((TIA_Gain)t);
        if (!HW_CaptureDual(probeRx, probeTx)) continue;
        uint8_t h = 0, l = 0;
        DSP_Clip(probeRx, &h, &l);
        if (!h && !l) {
            selectedTia = (TIA_Gain)t;
            tiaFound = 1;
            break;
        }
    }

    if (tiaFound) {
        static const AMP_Gain ampSweep[3] = {AMP_X1, AMP_X10, AMP_X100};
        (void)HW_SetTIA(selectedTia);
        for (uint8_t i = 0; i < 3U; i++) {
            (void)HW_SetAmplifier(ampSweep[i]);
            if (!HW_CaptureDual(probeRx, probeTx)) continue;
            uint8_t h = 0, l = 0;
            DSP_Clip(probeRx, &h, &l);
            if (!h && !l) selectedAmp = ampSweep[i];
            else if (h) break;
        }
    }

    *outTia = selectedTia;
    *outAmp = selectedAmp;
    return tiaFound != 0;
}

static bool nextLowerGain(TIA_Gain *tia, AMP_Gain *amp)
{
    static const AMP_Gain ampOrder[7] = {
        AMP_X1, AMP_X2, AMP_X5, AMP_X10, AMP_X20, AMP_X50, AMP_X100
    };

    for (uint8_t i = 1U; i < 7U; i++) {
        if (*amp == ampOrder[i]) {
            *amp = ampOrder[i - 1U];
            return true;
        }
    }

    if (*tia < TIA_100K) {
        *tia = (TIA_Gain)((uint8_t)(*tia) + 1U);
        *amp = AMP_X1;
        return true;
    }

    return false;
}

static void emitEvent(uint32_t endIndex,uint32_t flags) {
    PulseEvent e={0};
    e.event_id=++eventCounter;
    e.start_sample=eventStart;
    e.end_sample=endIndex;
    e.width_samples=eventLength;
    e.width_ms=(float)eventLength*1000.0f/FS_HZ;
    e.peak=eventPeak;
    e.baseline=eventBase;
    e.noise_sigma=eventNoise;
    e.tia_gain_index=tiaMeta;
    e.amp_gain_code=ampMeta;
    e.tx_reference=txRefLP;
    e.quality_flags=flags;
    char b[256];
    snprintf(b,sizeof(b),
      "PULSE,id=%lu,start=%lu,end=%lu,width_samples=%lu,width_ms=%.4f,peak=%.4f,baseline=%.4f,noise_sigma=%.4f,tia=%u,amp_code=%u,tx_ref=%.4f,flags=0x%08lX\r\n",
      (unsigned long)e.event_id,(unsigned long)e.start_sample,
      (unsigned long)e.end_sample,(unsigned long)e.width_samples,e.width_ms,
      e.peak,e.baseline,e.noise_sigma,e.tia_gain_index,e.amp_gain_code,
      e.tx_reference,(unsigned long)e.quality_flags);
    tx(b);
}

static void stepDownGainOnClip(TIA_Gain nextTia, AMP_Gain nextAmp)
{
    HW_SamplingTimerStop();
    (void)HAL_ADCEx_MultiModeStop_DMA(&hadc1);
    (void)HAL_ADC_Stop(&hadc2);

    if (inEvent) {
        emitEvent(sampleCounter, eventFlags | PULSE_Q_GAIN_CHANGED);
    }

    if (nextTia != currentTia) {
        (void)HW_SetTIA(nextTia);
    }
    (void)HW_SetAmplifier(nextAmp);

    currentTia = nextTia;
    currentAmp = nextAmp;
    PulseMode_SetGainMetadata((uint8_t)currentTia, (uint8_t)currentAmp);

    resetFilterState();
    __disable_irq();
    halfReady = 0;
    fullReady = 0;
    isrPendingFlags = 0;
    __enable_irq();
    pendingFlags |= PULSE_Q_GAIN_CHANGED;

    char msg[96];
    snprintf(msg, sizeof(msg), "PULSE_GAIN_STEP_DOWN,tia=%u,amp_code=%u\r\n",
             (unsigned)currentTia, (unsigned)currentAmp);
    tx(msg);

    if (HAL_ADC_Start(&hadc2) != HAL_OK ||
        HAL_ADCEx_MultiModeStart_DMA(&hadc1, dmaBuffer, PULSE_DMA_FRAMES) != HAL_OK) {
        (void)HAL_ADC_Stop(&hadc2);
        running = 0;
        HW_SetExtinctionLED(0);
        tx("PULSE_MODE=GAIN_RESTART_ERROR\r\n");
        return;
    }
    HW_SamplingTimerStart();
}

static void processOne(uint16_t rx,uint16_t txref)
{
    /* 20 samples/cycle, phase restarts only on the known DMA stream start.
       The sine/cosine references are coherent with the nominal 900 Hz carrier. */
    float phase=TWO_PI_F*(float)(sampleCounter%SAMPLES_PER_CYCLE)/(float)SAMPLES_PER_CYCLE;
    float x=(float)rx;
    float txv=(float)txref;
    if(sampleCounter==0U) {dcBase=x;txRefLP=txv;}
    dcBase += BASELINE_ALPHA*(x-dcBase);
    txRefLP += 0.01f*(txv-txRefLP);

    float centered=x-dcBase;
    iState += IIR_ALPHA*(centered*cosf(phase)-iState);
    qState += IIR_ALPHA*(centered*sinf(phase)-qState);
    float magnitude=2.0f*sqrtf(iState*iState+qState*qState);
    envLP += 0.20f*(magnitude-envLP);

    uint32_t flags = pendingFlags;
    if(rx>=ADC_CLIP_HIGH) { flags|=PULSE_Q_CLIPPED_HIGH; blockClipHigh++; }
    if(rx<=ADC_CLIP_LOW)  { flags|=PULSE_Q_CLIPPED_LOW;  blockClipLow++; }
    if(txRefLP<TX_REFERENCE_MIN) flags|=PULSE_Q_TX_LOW;

    /* Let the 900-Hz IIR demodulator settle (~3 carrier cycles / 3.33 ms, ~99.8%) before locking baseline. */
    if(!envelopeInitialized) {
        if (sampleCounter >= WARMUP_SAMPLES) {
            envBase=envLP;
            envelopeInitialized=1;
        }
        sampleCounter++;
        return;
    }
    float delta=envLP-envBase;
    envBase += BASELINE_ALPHA*delta;
    float absErr=fabsf(delta);
    noise += NOISE_ALPHA*(absErr-noise);
    if(noise<0.25f) noise=0.25f;

    float startThreshold=envBase+START_SIGMA*noise;
    float stopThreshold=envBase+RELEASE_SIGMA*noise;
    if(!inEvent) {
        if(envLP>startThreshold) {
            inEvent=1;eventStart=sampleCounter;eventLength=1;
            eventPeak=envLP;eventBase=envBase;eventNoise=noise;
            eventFlags=flags;
            pendingFlags=0;
        }
    } else {
        eventLength++;
        eventFlags |= flags;
        pendingFlags=0;
        if(envLP>eventPeak)eventPeak=envLP;
        if(envLP<=stopThreshold && eventLength>=MIN_EVENT_SAMPLES) {
            emitEvent(sampleCounter,eventFlags);
            inEvent=0;eventLength=0;eventFlags=0;
        }
    }
    sampleCounter++;
}

static bool process(const uint32_t *packed,uint16_t frames)
{
    if(!running||!packed)return false;
    blockClipHigh=0;
    blockClipLow=0;
    for(uint16_t i=0;i<frames;i++) {
        uint32_t v=packed[i];
        uint16_t rx=(uint16_t)(v&0xFFFFU);
        uint16_t txref=(uint16_t)(v>>16);
        processOne(rx,txref);
    }

    if ((uint32_t)(blockClipHigh + blockClipLow) >= CLIP_STEPDOWN_THRESHOLD) {
        TIA_Gain nextTia = currentTia;
        AMP_Gain nextAmp = currentAmp;
        if (nextLowerGain(&nextTia, &nextAmp)) {
            stepDownGainOnClip(nextTia, nextAmp);
            return true;
        }
    }
    return false;
}

void PulseMode_Init(void)
{
    running=0;halfReady=fullReady=0;eventCounter=0;
    resetFilterState();
    pendingFlags=0;isrPendingFlags=0;overruns=0;
    currentTia=TIA_100K;currentAmp=AMP_X1;
    tiaMeta=(uint8_t)currentTia;ampMeta=(uint8_t)currentAmp;
    initialized=1;
}

HAL_StatusTypeDef PulseMode_Start(void)
{
    if(!initialized)PulseMode_Init();
    if(running)return HAL_OK;

    HW_SamplingTimerStop();
    /* Ensure Backscatter LED is OFF and Extinction LED is ON (+60 ms driver settle). */
    HW_SetBackscatterLED(0);
    HW_SetExtinctionLED(1);

    /* Inherit last valid gain from TEST; run fallback sweep only if TEST hasn't succeeded yet. */
    if (!LegacyV4_GetLastGain(&currentTia, &currentAmp)) {
        (void)findFallbackGain(&currentTia, &currentAmp);
    }
    (void)HW_SetTIA(currentTia);
    (void)HW_SetAmplifier(currentAmp);
    PulseMode_SetGainMetadata((uint8_t)currentTia, (uint8_t)currentAmp);

    /* Switch the ADC1 DMA stream to circular mode for continuous pulse capture. */
    if(!setDmaMode(DMA_CIRCULAR)) {
        HW_SetExtinctionLED(0);
        return HAL_ERROR;
    }

    if (HAL_ADC_Start(&hadc2) != HAL_OK) {
        HW_SetExtinctionLED(0);
        return HAL_ERROR;
    }
    HAL_StatusTypeDef s=HAL_ADCEx_MultiModeStart_DMA(&hadc1,dmaBuffer,PULSE_DMA_FRAMES);
    if(s!=HAL_OK) {
        (void)HAL_ADC_Stop(&hadc2);
        HW_SetExtinctionLED(0);
        return s;
    }

    resetFilterState();
    eventCounter=0;pendingFlags=0;isrPendingFlags=0;halfReady=0;fullReady=0;overruns=0;
    running=1;
    /* Start the timer only after DMA is armed; TIM8 TRGO clocks both ADCs. */
    HW_SamplingTimerStart();

    char msg[96];
    snprintf(msg,sizeof(msg),"PULSE_MODE=RUNNING,tia=%u,amp_code=%u\r\n",
             (unsigned)currentTia,(unsigned)currentAmp);
    tx(msg);
    return HAL_OK;
}

void PulseMode_Stop(void)
{
    if(!running)return;
    running=0;
    HW_SamplingTimerStop();
    (void)HAL_ADCEx_MultiModeStop_DMA(&hadc1);
    (void)HAL_ADC_Stop(&hadc2);
    HW_SetExtinctionLED(0);
    HW_SetBackscatterLED(0);
    (void)setDmaMode(DMA_NORMAL);
    if(inEvent)emitEvent(sampleCounter,eventFlags);
    inEvent=0;eventLength=0;eventFlags=0;
    tx("PULSE_MODE=STOPPED\r\n");
}

bool PulseMode_IsRunning(void){return running!=0;}
void PulseMode_ProcessHalfBuffer(const uint32_t *p,uint16_t n){(void)process(p,n);}
void PulseMode_ProcessFullBuffer(const uint32_t *p,uint16_t n){(void)process(p,n);}

void PulseMode_PrintStatus(void)
{
    char b[192];
    snprintf(b,sizeof(b),"PULSE_STATUS,running=%u,samples=%lu,events=%lu,overruns=%lu,tia=%u,amp_code=%u,baseline=%.4f,noise=%.4f,envelope=%.4f\r\n",
      running,(unsigned long)sampleCounter,(unsigned long)eventCounter,
      (unsigned long)overruns,(unsigned)currentTia,(unsigned)currentAmp,envBase,noise,envLP);
    tx(b);
}

void PulseMode_SetGainMetadata(uint8_t t,uint8_t a){tiaMeta=t;ampMeta=a;}

/* DMA callbacks are forwarded here from HAL callbacks in the app.
   Process outside ISR: callback only sets flags; main loop drains blocks. */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1 && running) {
        if (halfReady) {
            overruns++;
            isrPendingFlags |= PULSE_Q_BUFFER_OVERRUN;
        }
        halfReady = 1;
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) {
        if (running) {
            if (fullReady) {
                overruns++;
                isrPendingFlags |= PULSE_Q_BUFFER_OVERRUN;
            }
            fullReady = 1;
        } else {
            HW_Acquisition_DMAComplete();
        }
    }
}

void PulseMode_Service(void)
{
    if(!running)return;
    if (isrPendingFlags) {
        __disable_irq();
        pendingFlags |= isrPendingFlags;
        isrPendingFlags = 0;
        __enable_irq();
    }
    if(halfReady){
        halfReady=0;
        if(process(dmaBuffer,PULSE_HALF_FRAMES)) return;
    }
    if(fullReady){
        fullReady=0;
        (void)process(&dmaBuffer[PULSE_HALF_FRAMES],PULSE_HALF_FRAMES);
    }
}
