#include "mc02_joint_state.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

volatile MC02_JointState MC02_Joints;
static MC02_JointState state;
static void publish(void)
{
    int i;
    state.tracking_mask=state.reference_mask=state.fault_mask=state.zero_wait_mask=0;
    for(i=0;i<4;++i) {
        uint8_t bit=(uint8_t)(1U<<i);
        if(state.hip[i].tracking) state.tracking_mask|=bit;
        if(state.hip[i].referenced) state.reference_mask|=bit;
        if(state.hip[i].fault!=ANGLE_OK && state.hip[i].fault!=ANGLE_NOT_ZEROED && state.hip[i].fault!=ANGLE_ZERO_WAIT)
            state.fault_mask|=bit;
        if(state.hip[i].zero_wait) state.zero_wait_mask|=bit;
    }
    MC02_Joints=state;
}
void MC02_Joints_Init(void)
{
    int i; memset(&state,0,sizeof(state));
    for(i=0;i<4;++i) MotorAngle_Init(&state.hip[i]);
    publish();
}
void MC02_Joints_Input(uint8_t index,float raw_motor_rad,uint32_t now)
{
    if(index>=4) return;
    taskENTER_CRITICAL(); MotorAngle_Input(&state.hip[index],raw_motor_rad,now); publish(); taskEXIT_CRITICAL();
}
void MC02_Joints_ZeroBegin(void)
{
    int i; taskENTER_CRITICAL();
    if(++state.zero_epoch==0) ++state.zero_epoch;
    for(i=0;i<4;++i) MotorAngle_ZeroBegin(&state.hip[i]);
    publish(); taskEXIT_CRITICAL();
}
void MC02_Joints_ZeroTransmitted(uint8_t index,uint32_t now)
{
    if(index>=4) return;
    taskENTER_CRITICAL(); MotorAngle_ZeroTransmitted(&state.hip[index],now); publish(); taskEXIT_CRITICAL();
}
void MC02_Joints_ZeroAbort(void)
{
    int i; taskENTER_CRITICAL();
    for(i=0;i<4;++i) MotorAngle_ZeroAbort(&state.hip[i]);
    publish(); taskEXIT_CRITICAL();
}
void MC02_Joints_Tick(uint32_t now)
{
    int i; taskENTER_CRITICAL();
    for(i=0;i<4;++i) MotorAngle_Tick(&state.hip[i],now);
    publish(); taskEXIT_CRITICAL();
}
void MC02_Joints_GetSnapshot(MC02_JointState *out)
{
    if(!out) return;
    taskENTER_CRITICAL(); *out=state; taskEXIT_CRITICAL();
}
