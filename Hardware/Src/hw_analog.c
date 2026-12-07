#include "hw_analog.h"

#define TIA10_PORT GPIOB
#define TIA10_PIN  GPIO_PIN_0
#define TIA100K_PORT GPIOB
#define TIA100K_PIN  GPIO_PIN_1

#define GAIN_A_PORT GPIOD
#define GAIN_A_PIN GPIO_PIN_0
#define GAIN_B_PORT GPIOD
#define GAIN_B_PIN GPIO_PIN_1
#define GAIN_C_PORT GPIOD
#define GAIN_C_PIN GPIO_PIN_2
#define GAIN_INH_PORT GPIOD
#define GAIN_INH_PIN GPIO_PIN_3

typedef struct { uint8_t a,b,c; float gain; } GainEntry;
static const GainEntry gainTable[8] = {
    {0,0,0,1.0f}, {1,0,0,2.0f}, {0,1,0,5.0f}, {0,0,1,10.0f},
    {1,0,1,20.0f}, {0,1,1,50.0f}, {1,1,0,0.0f}, {1,1,1,100.0f}
};

void HW_SetBackscatterLED(uint8_t on) {
    GPIO_PinState next = on ? GPIO_PIN_SET : GPIO_PIN_RESET;
    GPIO_PinState prev = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, next);
    /* Wait 60 ms on OFF->ON transition so the LED driver stabilizes. */
    if (next == GPIO_PIN_SET && prev == GPIO_PIN_RESET) {
        HAL_Delay(60);
    }
}
void HW_SetExtinctionLED(uint8_t on) {
    GPIO_PinState next = on ? GPIO_PIN_SET : GPIO_PIN_RESET;
    GPIO_PinState prev = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, next);
    /* Wait 60 ms on OFF->ON transition so the LED driver stabilizes. */
    if (next == GPIO_PIN_SET && prev == GPIO_PIN_RESET) {
        HAL_Delay(60);
    }
}

HAL_StatusTypeDef HW_SetTIA(TIA_Gain gain)
{
    if (gain > TIA_100K) return HAL_ERROR;
    /* Break-before-make (10 ms > <2 ms W117DIP-7 release) + 25 ms HPF 120 Hz settling. */
    HAL_GPIO_WritePin(TIA10_PORT,TIA10_PIN,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(TIA100K_PORT,TIA100K_PIN,GPIO_PIN_RESET);
    HAL_Delay(10);
    if (gain == TIA_10M)
        HAL_GPIO_WritePin(TIA10_PORT,TIA10_PIN,GPIO_PIN_SET);
    else if (gain == TIA_100K)
        HAL_GPIO_WritePin(TIA100K_PORT,TIA100K_PIN,GPIO_PIN_SET);
    HAL_Delay(25);
    return HAL_OK;
}

HAL_StatusTypeDef HW_SetAmplifier(AMP_Gain gain)
{
    if ((unsigned)gain >= 8U || gain == AMP_CODE_110_RESERVED) return HAL_ERROR;
    const GainEntry *e = &gainTable[gain];

    /* 4053 inhibit is active HIGH per the agreed hardware definition. */
    HAL_GPIO_WritePin(GAIN_INH_PORT,GAIN_INH_PIN,GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GAIN_A_PORT,GAIN_A_PIN,e->a ? GPIO_PIN_SET:GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GAIN_B_PORT,GAIN_B_PIN,e->b ? GPIO_PIN_SET:GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GAIN_C_PORT,GAIN_C_PIN,e->c ? GPIO_PIN_SET:GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GAIN_INH_PORT,GAIN_INH_PIN,GPIO_PIN_RESET);
    /* Initial firmware wait. Actual analog settling must be verified on hardware. */
    HAL_Delay(1);
    return HAL_OK;
}

void HW_AnalogInit(void)
{
    HW_SetBackscatterLED(0);
    HW_SetExtinctionLED(0);
    HAL_GPIO_WritePin(GAIN_INH_PORT,GAIN_INH_PIN,GPIO_PIN_SET);
    (void)HW_SetTIA(TIA_100K);
    (void)HW_SetAmplifier(AMP_X1);
}

float HW_TIAOhms(TIA_Gain gain)
{
    static const float r[3] = {1.0e9f,9.90099e6f,9.9990e4f};
    return (gain <= TIA_100K) ? r[gain] : 0.0f;
}
float HW_AmplifierMultiplier(AMP_Gain gain)
{
    return ((unsigned)gain < 8U && gain != AMP_CODE_110_RESERVED) ? gainTable[gain].gain : 0.0f;
}
