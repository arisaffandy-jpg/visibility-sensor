#include "hw_acquisition.h"
#include <string.h>
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "pulse_mode.h"

#define N 600U
static uint32_t dualPacked[N];
static volatile uint8_t dmaDone=0;
static volatile uint8_t dmaError=0;

extern ADC_HandleTypeDef hadc1, hadc2, hadc3;
extern TIM_HandleTypeDef htim1, htim8;

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if(hadc->Instance==ADC1) dmaError=1;
}

void HW_Acquisition_DMAComplete(void) { dmaDone=1; }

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

static bool setDualMode(void)
{
    ADC_MultiModeTypeDef mm = {0};
    mm.Mode = ADC_DUALMODE_REGSIMULT;
    mm.DMAAccessMode = ADC_DMAACCESSMODE_2;
    mm.TwoSamplingDelay = ADC_TWOSAMPLINGDELAY_5CYCLES;
    return HAL_ADCEx_MultiModeConfigChannel(&hadc1, &mm) == HAL_OK;
}

void HW_SamplingTimerStop(void)
{
    HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_1);
}

void HW_SamplingTimerStart(void)
{
    __HAL_TIM_SET_COUNTER(&htim8, 0);
    __HAL_TIM_CLEAR_FLAG(&htim8, TIM_FLAG_CC1);
    /* Align capture start to TIM1 update (PA8 rising edge) for consistent lock-in phase. */
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    uint32_t waitStart = HAL_GetTick();
    while (__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_UPDATE) == RESET && (HAL_GetTick() - waitStart) < 5U) {}
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);

    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
}

static bool configureADCChannel(ADC_HandleTypeDef *h,uint32_t channel)
{
    ADC_ChannelConfTypeDef c={0};
    c.Channel=channel; c.Rank=1; c.SamplingTime=ADC_SAMPLETIME_84CYCLES;
    return HAL_ADC_ConfigChannel(h,&c)==HAL_OK;
}

bool HW_ADC_Init(void)
{
    /* ADC1 master + ADC2 slave dual regular simultaneous.
       ADC3 is independent and must not be set to a dual mode. */
    if(!configureADCChannel(&hadc1,ADC_CHANNEL_1)) return false;
    if(!configureADCChannel(&hadc2,ADC_CHANNEL_2)) return false;
    if(!configureADCChannel(&hadc3,ADC_CHANNEL_12)) return false;
    return true;
}

bool HW_CaptureDual(uint16_t *rx,uint16_t *txref)
{
    memset(dualPacked,0,sizeof(dualPacked)); dmaDone=0; dmaError=0;
    /* Legacy V4 is a finite 600-frame capture: use DMA normal mode. */
    if(hadc1.DMA_Handle!=NULL && hadc1.DMA_Handle->Init.Mode!=DMA_NORMAL) {
        if(!setDmaMode(DMA_NORMAL)) return false;
    }
    HW_SamplingTimerStop();

    /* DMA access mode 2 packs ADC2 in upper halfword and ADC1 in lower.
       HAL_ADCEx_MultiModeStart_DMA only enables ADC1, so ADC2 must be started explicitly. */
    if(HAL_ADC_Start(&hadc2)!=HAL_OK) return false;
    if(HAL_ADCEx_MultiModeStart_DMA(&hadc1,dualPacked,N)!=HAL_OK) {
        (void)HAL_ADC_Stop(&hadc2);
        return false;
    }
    HW_SamplingTimerStart();

    uint32_t start=HAL_GetTick();
    while(!dmaDone && !dmaError && (HAL_GetTick()-start)<250U) {}
    HW_SamplingTimerStop();
    (void)HAL_ADCEx_MultiModeStop_DMA(&hadc1);
    (void)HAL_ADC_Stop(&hadc2);

    if(!dmaDone || dmaError) return false;
    for(unsigned i=0;i<N;i++){
        rx[i]=(uint16_t)(dualPacked[i]&0xFFFFU);
        txref[i]=(uint16_t)(dualPacked[i]>>16);
    }
    return true;
}

static bool captureSingle(ADC_HandleTypeDef *h,uint32_t channel,uint16_t *out)
{
    HW_SamplingTimerStop();
    if(!configureADCChannel(h,channel)) return false;
    if(HAL_ADC_Start(h)!=HAL_OK) return false;
    HW_SamplingTimerStart();
    for(unsigned i=0;i<N;i++){
        if(HAL_ADC_PollForConversion(h,2U)!=HAL_OK){
            HW_SamplingTimerStop(); (void)HAL_ADC_Stop(h); return false;
        }
        out[i]=(uint16_t)HAL_ADC_GetValue(h);
    }
    HW_SamplingTimerStop();
    (void)HAL_ADC_Stop(h);
    return true;
}

bool HW_CaptureRXContamination(uint16_t *out)
{
    bool ok = false;
    ADC_MultiModeTypeDef mm = {0};

    /* This routine is only called between captures, never during Pulse Mode. */
    if (out == NULL || PulseMode_IsRunning()) return false;
    HW_SamplingTimerStop();
    (void)HAL_ADCEx_MultiModeStop_DMA(&hadc1);
    (void)HAL_ADC_Stop(&hadc1);
    (void)HAL_ADC_Stop(&hadc2);

    /* Temporarily make ADC1 independent to sample PC5 / ADC1_IN15. */
    mm.Mode = ADC_MODE_INDEPENDENT;
    if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &mm) != HAL_OK) goto restore;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T8_TRGO;
    hadc1.Init.NbrOfConversion = 1;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) goto restore;
    ok = captureSingle(&hadc1, ADC_CHANNEL_15, out);

restore:
    HW_SamplingTimerStop();
    (void)HAL_ADC_Stop(&hadc1);
    (void)HAL_ADC_Stop(&hadc2);
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T8_TRGO;
    hadc1.Init.NbrOfConversion = 1;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) return false;
    if (!configureADCChannel(&hadc1, ADC_CHANNEL_1)) return false;
    if (!configureADCChannel(&hadc2, ADC_CHANNEL_2)) return false;
    if (!setDualMode()) return false;
    return ok;
}
bool HW_CaptureTXContamination(uint16_t *out)
{
    hadc3.Init.ContinuousConvMode=DISABLE;
    hadc3.Init.ExternalTrigConv=ADC_EXTERNALTRIGCONV_T8_TRGO;
    hadc3.Init.ExternalTrigConvEdge=ADC_EXTERNALTRIGCONVEDGE_RISING;
    if(HAL_ADC_Init(&hadc3)!=HAL_OK) return false;
    return captureSingle(&hadc3,ADC_CHANNEL_12,out);
}
