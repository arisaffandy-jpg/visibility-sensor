#include "visibility_sensor.h"
#include "legacy_v4.h"
#include "pulse_mode.h"
#include "hw_analog.h"
#include "usart.h"
#include <string.h>
#include <ctype.h>

static char cmd[48];
static uint8_t cmdLen=0;

/* Debounced STM32F4-Discovery B1 (PA0) button state. */
static GPIO_PinState buttonRawPrevious = GPIO_PIN_RESET;
static GPIO_PinState buttonStable = GPIO_PIN_RESET;
static uint32_t buttonLastChangeTick = 0U;
static void sendText(const char *s){(void)HAL_UART_Transmit(&huart3,(uint8_t*)s,(uint16_t)strlen(s),HAL_MAX_DELAY);}

static bool parseTiaToken(const char *tok, TIA_Gain *out)
{
    if (!tok || !out) return false;
    if (!strcmp(tok, "22M") || !strcmp(tok, "22MOHM") || !strcmp(tok, "0")) {
        *out = TIA_22M;
        return true;
    }
    if (!strcmp(tok, "220K") || !strcmp(tok, "220KOHM") || !strcmp(tok, "1")) {
        *out = TIA_220K;
        return true;
    }
    return false;
}

static bool parseAmpToken(const char *tok, AMP_Gain *out)
{
    if (!tok || !out) return false;
    static const struct { const char *a; const char *b; const char *c; AMP_Gain val; } map[7] = {
        {"1", "1X", "X1", AMP_X1},
        {"2", "2X", "X2", AMP_X2},
        {"5", "5X", "X5", AMP_X5},
        {"10", "10X", "X10", AMP_X10},
        {"20", "20X", "X20", AMP_X20},
        {"50", "50X", "X50", AMP_X50},
        {"100", "100X", "X100", AMP_X100}
    };
    for (unsigned i = 0; i < 7U; i++) {
        if (!strcmp(tok, map[i].a) || !strcmp(tok, map[i].b) || !strcmp(tok, map[i].c)) {
            *out = map[i].val;
            return true;
        }
    }
    return false;
}

static bool parseManualArgs(char *args, TIA_Gain *tia, AMP_Gain *amp)
{
    char *t1 = strtok(args, " ,\t");
    char *t2 = strtok(NULL, " ,\t");
    if (!t1 || !t2) return false;
    return parseTiaToken(t1, tia) && parseAmpToken(t2, amp);
}

void VisibilitySensor_Init(void)
{
    LegacyV4_Init();
    sendText("\r\nVisibility Sensor STM32F407 - Legacy V4 port\r\n");
    sendText("PWM target 900 Hz; sampling target 18 kSPS; N=600; 30 envelope points.\r\n");
    sendText("RX main PA1/ADC1_IN1; TX reference PA2/ADC2_IN2.\r\n");
    sendText("RX contamination PC5/ADC1_IN15 standalone; TX contamination PC2/ADC3_IN12 standalone.\r\n");
    sendText("TIA 22M/220k (2 reed relays); 74HCT4053 amplifier max x100.\r\n");
    sendText("Commands: TEST, TEST_MANUAL <22M|220K> <1X..100X>, PULSE, PULSE_MANUAL <22M|220K> <1X..100X>, PULSESTOP, PULSESTATUS, HELP\r\n");
}

void VisibilitySensor_HandleCommand(const char *s)
{
    char c[48]; size_t n=strlen(s); if(n>=sizeof(c))n=sizeof(c)-1;
    for(size_t i=0;i<n;i++)c[i]=(char)toupper((unsigned char)s[i]);c[n]=0;

    char *sp = strpbrk(c, " ,\t");
    char *op = c;
    char *args = NULL;
    if (sp != NULL) {
        *sp = 0;
        args = sp + 1;
    }

    if(!strcmp(op,"TEST")) LegacyV4_RunOnce();
    else if(!strcmp(op,"TEST_MANUAL")) {
        TIA_Gain tia; AMP_Gain amp;
        if (!args || !parseManualArgs(args, &tia, &amp)) {
            sendText("Usage: TEST_MANUAL <22M|220K> <1X|2X|5X|10X|20X|50X|100X>\r\n");
        } else {
            (void)LegacyV4_RunManual(tia, amp);
        }
    }
    else if(!strcmp(op,"PULSE")){ if(PulseMode_Start()!=HAL_OK) sendText("PULSE_MODE=START_ERROR\r\n"); }
    else if(!strcmp(op,"PULSE_MANUAL") || !strcmp(op,"PULSED_MANUAL")) {
        TIA_Gain tia; AMP_Gain amp;
        if (!args || !parseManualArgs(args, &tia, &amp)) {
            sendText("Usage: PULSE_MANUAL <22M|220K> <1X|2X|5X|10X|20X|50X|100X>\r\n");
        } else if (PulseMode_StartManual(tia, amp) != HAL_OK) {
            sendText("PULSE_MODE=START_ERROR\r\n");
        }
    }
    else if(!strcmp(op,"PULSED")) {
        char *sub = args ? strtok(args, " ,\t") : NULL;
        char *rest = sub ? strtok(NULL, "") : NULL;
        TIA_Gain tia; AMP_Gain amp;
        if (!sub || strcmp(sub, "MANUAL") || !rest || !parseManualArgs(rest, &tia, &amp)) {
            sendText("Usage: PULSED MANUAL <22M|220K> <1X|2X|5X|10X|20X|50X|100X>\r\n");
        } else if (PulseMode_StartManual(tia, amp) != HAL_OK) {
            sendText("PULSE_MODE=START_ERROR\r\n");
        }
    }
    else if(!strcmp(op,"PULSESTOP")) PulseMode_Stop();
    else if(!strcmp(op,"PULSESTATUS")) PulseMode_PrintStatus();
    else if(!strcmp(op,"HELP")) sendText("Commands: TEST, TEST_MANUAL <22M|220K> <1X..100X>, PULSE, PULSE_MANUAL <22M|220K> <1X..100X>, PULSESTOP, PULSESTATUS, HELP\r\n");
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
    PulseMode_Service();
}
void VisibilitySensor_RunOnce(void){LegacyV4_RunOnce();}
