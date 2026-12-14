#include "legacy_dsp.h"
#include <math.h>
#define PI_D 3.14159265358979323846

void DSP_LockIn900_IQ(const uint16_t *x, float *outI, float *outQ)
{
    double mean=0,cs=0,sn=0;
    for (unsigned i=0;i<VS_ADC_N;i++) mean += x[i];
    mean /= VS_ADC_N;
    for (unsigned i=0;i<VS_ADC_N;i++) {
        double p=2.0*PI_D*(double)(i%20U)/20.0;
        double v=(double)x[i]-mean;
        cs += v*cos(p); sn += v*sin(p);
    }
    if (outI) *outI = (float)(2.0*cs/VS_ADC_N);
    if (outQ) *outQ = (float)(2.0*sn/VS_ADC_N);
}
float DSP_Fundamental900(const uint16_t *x)
{
    float i=0.0f,q=0.0f;
    DSP_LockIn900_IQ(x,&i,&q);
    return sqrtf(i*i+q*q);
}
float DSP_Fundamental900_Calibrated(const uint16_t *x, float offI, float offQ)
{
    float i=0.0f,q=0.0f;
    DSP_LockIn900_IQ(x,&i,&q);
    float di=i-offI, dq=q-offQ;
    return sqrtf(di*di+dq*dq);
}
void DSP_Fundamental900_Pair(const uint16_t *x, float offI, float offQ, float *outRaw, float *outCal)
{
    float i=0.0f,q=0.0f;
    DSP_LockIn900_IQ(x,&i,&q);
    if (outRaw) *outRaw = sqrtf(i*i+q*q);
    float di=i-offI, dq=q-offQ;
    if (outCal) *outCal = sqrtf(di*di+dq*dq);
}
void DSP_Envelope900_Calibrated(const uint16_t *x, float offI, float offQ, float *env)
{
    double dc=0;
    for(unsigned i=0;i<VS_ADC_N;i++) dc += x[i];
    dc /= VS_ADC_N;
    for(unsigned c=0;c<VS_ENV_N;c++) {
        double cs=0,sn=0;
        for(unsigned n=0;n<20;n++) {
            double v=(double)x[c*20U+n]-dc;
            double p=2.0*PI_D*n/20.0;
            cs += v*cos(p); sn += v*sin(p);
        }
        float di=(float)(2.0*cs/20.0)-offI;
        float dq=(float)(2.0*sn/20.0)-offQ;
        env[c]=sqrtf(di*di+dq*dq);
    }
}
void DSP_Envelope900(const uint16_t *x,float *env)
{
    DSP_Envelope900_Calibrated(x,0.0f,0.0f,env);
}
void DSP_EnvelopeFeatures(const float *e,float *mean,float *rms,float *sd,
 float *peak,float *p2p,float *crest,float *skew,float *kurt,
 uint16_t *events,float *maxMs,float *meanMs)
{
    double s=0, m2=0,m3=0,m4=0,sq=0;
    float mn=INFINITY; *peak=0;
    for(unsigned i=0;i<VS_ENV_N;i++) {
        s+=e[i]; if(e[i]>*peak)*peak=e[i]; if(e[i]<mn)mn=e[i];
    }
    *mean=(float)(s/VS_ENV_N); *p2p=*peak-mn;
    for(unsigned i=0;i<VS_ENV_N;i++) {
        double d=(double)e[i]-*mean, d2=d*d;
        sq+=(double)e[i]*e[i]; m2+=d2; m3+=d2*d; m4+=d2*d2;
    }
    m2/=VS_ENV_N; m3/=VS_ENV_N; m4/=VS_ENV_N;
    *sd=(float)sqrt(m2); *rms=(float)sqrt(sq/VS_ENV_N);
    *crest=(*sd>1e-9f)?(*peak-*mean)/ *sd:0;
    if(m2>1e-18){*skew=(float)(m3/pow(m2,1.5));*kurt=(float)(m4/(m2*m2));}
    else {*skew=0;*kurt=0;}

    /* Original V4 provisional event threshold: mean + 2*population SD. */
    float th=*mean+2.0f**sd; uint8_t run=0; uint16_t total=0; *events=0;
    *maxMs=0; *meanMs=0;
    for(unsigned i=0;i<VS_ENV_N;i++) {
        if(e[i]>th) run++;
        else if(run) {
            (*events)++; total+=run;
            float d=run*(1000.0f/900.0f); if(d>*maxMs)*maxMs=d; run=0;
        }
    }
    if(run){(*events)++;total+=run;float d=run*(1000.0f/900.0f);if(d>*maxMs)*maxMs=d;}
    if(*events)*meanMs=(total*(1000.0f/900.0f))/ *events;
}
void DSP_Clip(const uint16_t *x,uint8_t *high,uint8_t *low)
{
    *high=0;*low=0;
    for(unsigned i=0;i<VS_ADC_N;i++){
        if(x[i]>=4000U)*high=1;
        if(x[i]<=20U)*low=1;
    }
}
