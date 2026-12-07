#include "visibility_sensor.h"
#include "legacy_v4.h"
#include "pulse_mode.h"
#include "usart.h"
#include <string.h>
#include <ctype.h>

static char cmd[32];
static uint8_t cmdLen=0;

/* Debounced STM32F4-Discovery B1 (PA0) button state. */
static GPIO_PinState buttonRawPrevious = GPIO_PIN_RESET;
static GPIO_PinState buttonStable = GPIO_PIN_RESET;
static uint32_t buttonLastChangeTick = 0U;
static void sendText(const char *s){(void)HAL_UART_Transmit(&huart3,(uint8_t*)s,(uint16_t)strlen(s),HAL_MAX_DELAY);}

void VisibilitySensor_Init(void)
{
    LegacyV4_Init();
    sendText("\r\nVisibility Sensor STM32F407 - Legacy V4 port\r\n");
    sendText("PWM target 900 Hz; sampling target 18 kSPS; N=600; 30 envelope points.\r\n");
    sendText("RX main PA1/ADC1_IN1; TX reference PA2/ADC2_IN2.\r\n");
    sendText("RX contamination PC5/ADC1_IN15 standalone; TX contamination PC2/ADC3_IN12 standalone.\r\n");
    sendText("TIA 1G/9.901M/99.99k; 74HCT4053 amplifier max x100.\r\n");
    sendText("Commands: TEST, TEST1, TEST2, STOP, DUMP1, PULSE, PULSESTOP, PULSESTATUS, HELP\r\n");
}

void VisibilitySensor_HandleCommand(const char *s)
{
    char c[32]; size_t n=strlen(s); if(n>=sizeof(c))n=sizeof(c)-1;
    for(size_t i=0;i<n;i++)c[i]=(char)toupper((unsigned char)s[i]);c[n]=0;
    if(!strcmp(c,"TEST"))LegacyV4_RunOnce();
    else if(!strcmp(c,"TEST1"))LegacyV4_Test1();
    else if(!strcmp(c,"TEST2"))LegacyV4_StartTest2();
    else if(!strcmp(c,"STOP"))LegacyV4_StopTest2();
    else if(!strcmp(c,"DUMP1"))LegacyV4_DumpTest1();
    else if(!strcmp(c,"PULSE")){ if(PulseMode_Start()!=HAL_OK) sendText("PULSE_MODE=START_ERROR\r\n"); }
    else if(!strcmp(c,"PULSESTOP"))PulseMode_Stop();
    else if(!strcmp(c,"PULSESTATUS"))PulseMode_PrintStatus();
    else if(!strcmp(c,"HELP"))sendText("Commands: TEST, TEST1, TEST2, STOP, DUMP1, PULSE, PULSESTOP, PULSESTATUS, HELP\r\n");
    else sendText("Unknown command. Send HELP.\r\n");
}
static void serviceUserButton(void)
{
    GPIO_PinState raw = HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);
    uint32_t now = HAL_GetTick();

    if (raw != buttonRawPrevious) {
        buttonRawPrevious = raw;
        buttonLastChangeTick = now;
    }

    /* Require 30 ms stable state to reject mechanical bounce. */
    if ((uint32_t)(now - buttonLastChangeTick) >= 30U && raw != buttonStable) {
        buttonStable = raw;
        if (buttonStable == GPIO_PIN_SET) {
            sendText("\r\nB1 USER button: TEST start\r\n");
            VisibilitySensor_HandleCommand("TEST");
        }
    }
}

void VisibilitySensor_Task(void)
{
    uint8_t ch;
    serviceUserButton();
    while(HAL_UART_Receive(&huart3,&ch,1,0)==HAL_OK){
        if(ch=='\r'||ch=='\n'){
            if(cmdLen){cmd[cmdLen]=0;VisibilitySensor_HandleCommand(cmd);cmdLen=0;}
        } else if(cmdLen<sizeof(cmd)-1) cmd[cmdLen++]=(char)ch;
        else {cmdLen=0;sendText("Command too long.\r\n");}
    }
    LegacyV4_ServiceTest2();
    PulseMode_Service();
}
void VisibilitySensor_RunOnce(void){LegacyV4_RunOnce();}
