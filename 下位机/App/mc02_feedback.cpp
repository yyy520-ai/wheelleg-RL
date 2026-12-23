#include "mc02_feedback.h"
#include "mc02_control_config.h"
#include "mc02_joint_state.h"
#include "mc02_imu.h"
#include "mc02_imu_config.h"
#include "mc02_wheel_torque.h"
#include "app_motor_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include <float.h>
#include <math.h>
#include <string.h>

volatile MC02_FeedbackState MC02_Feedback;
static struct {
    MC02_IMU_State imu;
    MC02_JointState joints;
    DM_Motor_measure_t hips[4];
    motor_measure_t wheels[2];
    MC02_WheelTorqueCounters commands;
} source;
static MC02_FeedbackState next;
static struct { float position,velocity; uint32_t stamp; uint8_t seeded,valid; } derivative[4];
static uint32_t last_zero_epoch,sequence;

static int finite_value(float value) { return value==value && value<=FLT_MAX && value>=-FLT_MAX; }
static int sign_known(int8_t value) { return value==1 || value==-1; }
static uint32_t age(uint32_t now,uint32_t then,int seen)
{
    int32_t delta=(int32_t)(now-then);
    return seen ? (delta>0 ? (uint32_t)delta : 0U) : 0xffffffffU;
}
void MC02_Feedback_Init(void)
{
    memset(&source,0,sizeof(source)); memset(&next,0,sizeof(next));
    memset(derivative,0,sizeof(derivative)); last_zero_epoch=sequence=0;
    taskENTER_CRITICAL(); memset((void *)&MC02_Feedback,0,sizeof(MC02_Feedback)); taskEXIT_CRITICAL();
}
int MC02_Feedback_GetSnapshot(MC02_FeedbackState *out)
{
    if(!out) return 0;
    taskENTER_CRITICAL(); memcpy(out,(const void *)&MC02_Feedback,sizeof(*out)); taskEXIT_CRITICAL();
    return out->valid;
}
void MC02_Feedback_Poll(uint32_t now_ms)
{
    unsigned i; float norm=0,w,x,y,z; int good;
    /* Receive task writers use the same critical section around whole decode. */
    taskENTER_CRITICAL();
    MC02_Joints_Tick(now_ms);
    MC02_Joints_GetSnapshot(&source.joints);
    (void)MC02_IMU_GetSnapshot(&source.imu);
    MC02_WheelTorque_GetCounters(&source.commands);
    for(i=0;i<4;++i) source.hips[i]=*MC02_HipFeedback[i];
    for(i=0;i<2;++i) source.wheels[i]=*MC02_WheelFeedback[i];
    taskEXIT_CRITICAL();

    memset(&next,0,sizeof(next)); next.sample_time_ms=now_ms; next.sequence=++sequence;
    next.zero_epoch=source.joints.zero_epoch;
    next.hip_position_scale_confirmed=(uint8_t)(MC02_HipPositionScaleConfirmed!=0);
    next.tracking_mask=source.joints.tracking_mask;
    next.reference_mask=source.joints.reference_mask;
    next.zero_wait_mask=source.joints.zero_wait_mask;
    next.joint_fault_mask=source.joints.fault_mask;
    next.imu_state=source.imu.state; next.imu_error=source.imu.error;
    next.imu_age_ms=age(now_ms,source.imu.sample_time_ms,source.imu.sequence!=0);
    next.imu_temperature_c=source.imu.temperature_c;
    good=source.imu.valid && source.imu.state==MC02_IMU_READY && next.imu_age_ms<=MC02_IMU_MAX_AGE_MS;
    for(i=0;i<4;++i) {
        if(!finite_value(source.imu.quaternion_wxyz[i])) good=0;
        norm+=source.imu.quaternion_wxyz[i]*source.imu.quaternion_wxyz[i];
    }
    for(i=0;i<3;++i) if(!finite_value(source.imu.gyro_rad_s[i]) ||
        !finite_value(source.imu.accel_m_s2[i]) || !finite_value(source.imu.rpy_rad[i])) good=0;
    if(!(norm>.64f && norm<1.44f)) good=0;
    if(good) {
        norm=sqrtf(norm);
        for(i=0;i<4;++i) next.quaternion_wxyz[i]=source.imu.quaternion_wxyz[i]/norm;
        for(i=0;i<3;++i) {
            next.gyro_body_rad_s[i]=source.imu.gyro_rad_s[i];
            next.accel_body_m_s2[i]=source.imu.accel_m_s2[i]; next.rpy_rad[i]=source.imu.rpy_rad[i];
        }
        w=next.quaternion_wxyz[0]; x=next.quaternion_wxyz[1]; y=next.quaternion_wxyz[2]; z=next.quaternion_wxyz[3];
        next.gravity_body[0]=2*(w*y-x*z);
        next.gravity_body[1]=-2*(y*z+w*x);
        next.gravity_body[2]=-1+2*(x*x+y*y); next.imu_valid=1;
    }
    if(last_zero_epoch!=next.zero_epoch) {
        memset(derivative,0,sizeof(derivative)); last_zero_epoch=next.zero_epoch;
    }
    for(i=0;i<4;++i) {
        const MotorAngle *hip=&source.joints.hip[i]; uint8_t bit=(uint8_t)(1U<<i);
        const DM_Motor_measure_t *raw=&source.hips[i];
        next.hip_output_rad[i]=finite_value(hip->output_rad) ? hip->output_rad : 0;
        next.hip_age_ms[i]=age(now_ms,hip->last_rx_ms,hip->seen);
        next.hip_feedback_count[i]=raw->feedback_count;
        next.hip_state[i]=raw->state; next.hip_angle_fault[i]=hip->fault;
        next.hip_temperature_mos_c[i]=raw->temperature_MOS; next.hip_temperature_rotor_c[i]=raw->temperature_Rotro;
        next.hip_raw_velocity[i]=raw->VEl.fdata; next.hip_raw_torque[i]=raw->Torque.fdata;
        /* DM protocol: 0 disabled, 1 enabled; 8..14 are driver fault codes. */
        if(raw->state>=8 && raw->state<=14) next.dm_fault_mask|=bit;
        good=hip->seen && hip->tracking && hip->referenced && !hip->zero_wait &&
             hip->fault==ANGLE_OK && next.hip_age_ms[i]<=MC02_FEEDBACK_MAX_AGE_MS && finite_value(hip->output_rad);
        if(!good) { memset(&derivative[i],0,sizeof(derivative[i])); continue; }
        next.hip_position_valid_mask|=bit;
        if(!derivative[i].seeded) {
            derivative[i].position=hip->output_rad; derivative[i].stamp=hip->last_rx_ms; derivative[i].seeded=1;
        } else if(hip->last_rx_ms!=derivative[i].stamp) {
            uint32_t dt=hip->last_rx_ms-derivative[i].stamp;
            derivative[i].valid=0;
            if(dt>0 && dt<=MC02_FEEDBACK_MAX_AGE_MS) {
                derivative[i].velocity=(hip->output_rad-derivative[i].position)*(1000.0f/(float)dt);
                derivative[i].valid=(uint8_t)finite_value(derivative[i].velocity);
            }
            derivative[i].position=hip->output_rad; derivative[i].stamp=hip->last_rx_ms;
        }
        if(derivative[i].valid) {
            next.hip_output_rad_s[i]=derivative[i].velocity; next.hip_velocity_valid_mask|=bit;
        }
        if(next.hip_position_scale_confirmed && sign_known(MC02_HipModelSign[i]) && finite_value(MC02_HipQRefRad[i])) {
            next.hip_position_rad[i]=MC02_HipQRefRad[i]+MC02_HipModelSign[i]*hip->output_rad;
            if(derivative[i].valid) {
                next.hip_velocity_rad_s[i]=MC02_HipModelSign[i]*derivative[i].velocity;
                next.hip_model_valid_mask|=bit;
            }
        }
    }
    for(i=0;i<2;++i) {
        const motor_measure_t *wheel=&source.wheels[i]; uint8_t bit=(uint8_t)(1U<<i);
        next.wheel_age_ms[i]=age(now_ms,wheel->last_feedback_ms,wheel->feedback_count!=0);
        next.wheel_feedback_count[i]=wheel->feedback_count; next.wheel_rotor_rpm[i]=wheel->speed_rpm;
        next.wheel_raw_current[i]=wheel->given_current; next.wheel_temperature_c[i]=wheel->temperate;
        if(wheel->feedback_count && next.wheel_age_ms[i]<=MC02_FEEDBACK_MAX_AGE_MS && MC02_M3508_REDUCTION>0) {
            next.wheel_output_rad_s[i]=(float)wheel->speed_rpm*(6.283185307179586f/(60.0f*MC02_M3508_REDUCTION));
            next.wheel_valid_mask|=bit;
            if(sign_known(MC02_WheelModelSign[i])) {
                next.wheel_velocity_rad_s[i]=MC02_WheelModelSign[i]*next.wheel_output_rad_s[i]; next.wheel_model_valid_mask|=bit;
            }
        }
        next.wheel_command_age_ms[i]=age(now_ms,source.commands.last_submit_ms[i],source.commands.submitted_mask&bit);
        if((source.commands.submitted_mask&bit) && finite_value(source.commands.last_submitted_motor_nm[i]) &&
           fabsf(source.commands.last_submitted_motor_nm[i])<=MC02_WHEEL_TORQUE_LIMIT_NM) {
            next.previous_wheel_motor_torque_nm[i]=source.commands.last_submitted_motor_nm[i];
            next.previous_motor_torque_valid_mask|=bit;
            if(sign_known(MC02_WheelModelSign[i])) {
                next.previous_wheel_torque_nm[i]=MC02_WheelModelSign[i]*source.commands.last_submitted_motor_nm[i];
                next.previous_torque_valid_mask|=bit;
            }
        }
    }
    next.valid=(uint8_t)(next.imu_valid && next.hip_model_valid_mask==15 && next.wheel_model_valid_mask==3 &&
        next.previous_torque_valid_mask==3 && !next.dm_fault_mask);
    taskENTER_CRITICAL(); memcpy((void *)&MC02_Feedback,&next,sizeof(next)); taskEXIT_CRITICAL();
}
