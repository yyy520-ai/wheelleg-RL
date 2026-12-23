#include "mc02_vofa.h"
#include "mc02_imu_config.h"
#include "app_vofa.h"
#include <float.h>

volatile MC02_VofaCounters MC02_Vofa;

void MC02_Vofa_BuildChannels(const MC02_IMU_State *s,uint32_t now,float *c)
{
    int32_t delta=(int32_t)(now-s->sample_time_ms);
    uint32_t age=delta>0?(uint32_t)delta:0;
    c[0]=(float)now*.001f; c[1]=(float)s->sequence;
    for(unsigned i=0;i<3;++i) c[2+i]=s->rpy_rad[i];
    for(unsigned i=0;i<4;++i) c[5+i]=s->quaternion_wxyz[i];
    for(unsigned i=0;i<3;++i) {
        c[9+i]=s->gyro_rad_s[i]; c[12+i]=s->accel_m_s2[i]; c[18+i]=s->gyro_bias_rad_s[i];
    }
    c[15]=(float)s->state;
    c[16]=(s->valid && s->state==MC02_IMU_READY && age<=MC02_IMU_MAX_AGE_MS)?1.0f:0.0f;
    c[17]=s->temperature_c; c[21]=(float)age; c[22]=(float)s->error;
    c[23]=(float)s->calibration_samples;
    /* +Inf is the JustFloat delimiter. Never let invalid data look like a
     * delimiter: substitute zero and mark this whole sample invalid. */
    for(unsigned i=0;i<MC02_VOFA_CHANNELS;++i) {
        if(!(c[i]==c[i] && c[i]<=FLT_MAX && c[i]>=-FLT_MAX)) { c[i]=0; c[16]=0; }
    }
}
void MC02_Vofa_Poll(void)
{
    static uint8_t started=0,transmitting=0;
    static uint32_t last=0,tx_at=0;
    uint32_t now=HAL_GetTick();
    MC02_IMU_State sample; float channels[MC02_VOFA_CHANNELS];
    if(transmitting) {
        if(huart7.gState==HAL_UART_STATE_READY) transmitting=0;
        else if((uint32_t)(now-tx_at)>100U) {
            (void)HAL_UART_AbortTransmit(&huart7); transmitting=0; ++MC02_Vofa.tx_timeouts;
        }
    }
    if(started && (uint32_t)(now-last)<MC02_VOFA_PERIOD_MS) return;
    started=1; last=now;
    if(huart7.gState!=HAL_UART_STATE_READY) { ++MC02_Vofa.busy_drops; return; }
    (void)MC02_IMU_GetSnapshot(&sample);
    MC02_Vofa_BuildChannels(&sample,HAL_GetTick(),channels);
    HAL_StatusTypeDef result=vofa_justfloat_output(channels,MC02_VOFA_CHANNELS,&huart7);
    if(result==HAL_OK) {
        ++MC02_Vofa.frames;
        if(channels[16]==0) ++MC02_Vofa.invalid_frames;
        transmitting=1; tx_at=HAL_GetTick();
    } else if(result==HAL_BUSY) ++MC02_Vofa.busy_drops;
    else ++MC02_Vofa.tx_errors;
}
