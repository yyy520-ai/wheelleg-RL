#include "wheel_torque.h"
#include <float.h>
#include <string.h>

float MC02_WheelTorque_FromCommand(int16_t current_code)
{
    int32_t value=current_code;
    if(value>MC02_C620_CURRENT_MAX) value=MC02_C620_CURRENT_MAX;
    if(value<-MC02_C620_CURRENT_MAX) value=-MC02_C620_CURRENT_MAX;
    return (float)value*MC02_M3508_CURRENT_TO_TORQUE_NM;
}
int MC02_WheelTorque_Build(uint8_t wheel,float motor_output_nm,MC02_WheelTorqueFrame *out)
{
    float value; uint16_t bits; unsigned slot;
    if(!out) return 0;
    memset(out,0,sizeof(*out));
    if(wheel>MC02_WHEEL_LEFT || !(motor_output_nm==motor_output_nm &&
       motor_output_nm<=FLT_MAX && motor_output_nm>=-FLT_MAX)) return 0;
    if(motor_output_nm>MC02_WHEEL_TORQUE_LIMIT_NM) {
        motor_output_nm=MC02_WHEEL_TORQUE_LIMIT_NM; out->limited=1;
    } else if(motor_output_nm<-MC02_WHEEL_TORQUE_LIMIT_NM) {
        motor_output_nm=-MC02_WHEEL_TORQUE_LIMIT_NM; out->limited=1;
    }
    value=motor_output_nm*MC02_M3508_TORQUE_TO_CURRENT;
    if(value>MC02_C620_CURRENT_MAX) { value=MC02_C620_CURRENT_MAX; out->limited=1; }
    if(value<-MC02_C620_CURRENT_MAX) { value=-MC02_C620_CURRENT_MAX; out->limited=1; }
    out->current_code=(int16_t)value;
    out->motor_output_nm=MC02_WheelTorque_FromCommand(out->current_code);
    bits=(uint16_t)out->current_code; slot=(unsigned)wheel*2U;
    out->data[slot]=(uint8_t)(bits>>8); out->data[slot+1]=(uint8_t)bits;
    return 1;
}
