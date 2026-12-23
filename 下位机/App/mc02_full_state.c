#include "mc02_full_state.h"
#include "mc02_feedback.h"
#include "mc02_remote.h"
#include "mc02_joint_state.h"
#include "mc02_control_config.h"
#include "mc02_hip_control.h"
#include "FreeRTOS.h"
#include "task.h"
#include <float.h>
#include <string.h>

typedef char full_state_float_must_be_32_bits[sizeof(float)==4 ? 1 : -1];
static MC02_FeedbackState snapshot;
static void put16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void put32(uint8_t *p,uint32_t v)
{ unsigned i; for(i=0;i<4;++i) p[i]=(uint8_t)(v>>(8*i)); }
static void put64(uint8_t *p,uint64_t v)
{ unsigned i; for(i=0;i<8;++i) p[i]=(uint8_t)(v>>(8*i)); }
static int finite_value(float v) { return v==v && v<=FLT_MAX && v>=-FLT_MAX; }
static int finite_array(const float *v,unsigned count)
{ unsigned i; for(i=0;i<count;++i) if(!finite_value(v[i])) return 0; return 1; }
static void floats(uint8_t *p,const float *v,unsigned count)
{
    unsigned i; uint32_t bits;
    for(i=0;i<count;++i) {
        float value=finite_value(v[i]) ? v[i] : 0.0f;
        memcpy(&bits,&value,4); put32(p+4*i,bits);
    }
}
static uint32_t add_age(uint32_t source,uint32_t waiting)
{ return source>UINT32_MAX-waiting ? UINT32_MAX : source+waiting; }
static void age16(uint8_t *p,uint32_t value)
{ put16(p,(uint16_t)(value>=65535U ? 65535U : value)); }
static uint16_t crc16(const uint8_t *p,uint16_t count)
{
    uint16_t crc=0xffff; unsigned i;
    while(count--) {
        crc^=(uint16_t)*p++<<8;
        for(i=0;i<8;++i) crc=(uint16_t)((crc&0x8000) ? ((crc<<1)^0x1021) : (crc<<1));
    }
    return crc;
}
static uint16_t build_full(uint32_t session,uint32_t sequence,
    uint64_t now_us,uint32_t now_ms,uint8_t *out,uint16_t capacity,MC02_RemoteState *remote_copy)
{
    MC02_RemoteState remote; uint32_t current_zero,waiting; int32_t delta;
    uint8_t current_reference,current_fault,current_wait,*p; uint16_t flags=0;
    uint64_t stamp,elapsed_us; unsigned i;
    if(!out || !session || capacity<MC02_LINK_FULL_FRAME_SIZE) return 0;
    taskENTER_CRITICAL();
    (void)MC02_Feedback_GetSnapshot(&snapshot); remote=MC02_Remote;
    current_zero=MC02_Joints.zero_epoch;
    current_reference=MC02_Joints.reference_mask;
    current_fault=MC02_Joints.fault_mask; current_wait=MC02_Joints.zero_wait_mask;
    taskEXIT_CRITICAL();
    if(remote_copy) *remote_copy=remote;
    delta=(int32_t)(now_ms-snapshot.sample_time_ms);
    waiting=delta>0 ? (uint32_t)delta : 0U;
    elapsed_us=(uint64_t)waiting*1000U;
    stamp=elapsed_us<=now_us ? now_us-elapsed_us : 0;
    snapshot.imu_age_ms=add_age(snapshot.imu_age_ms,waiting);
    if(snapshot.imu_age_ms>20U || !finite_array(snapshot.quaternion_wxyz,4) ||
       !finite_array(snapshot.rpy_rad,3) || !finite_array(snapshot.gyro_body_rad_s,3) ||
       !finite_array(snapshot.accel_body_m_s2,3) || !finite_array(snapshot.gravity_body,3))
        snapshot.imu_valid=0;
    /* No old zero-cycle pose may be advertised as a usable model state. */
    if(snapshot.zero_epoch!=current_zero) {
        snapshot.hip_position_valid_mask=0; snapshot.hip_velocity_valid_mask=0;
        snapshot.hip_model_valid_mask=0; snapshot.reference_mask=0;
    } else snapshot.reference_mask&=current_reference;
    snapshot.joint_fault_mask|=current_fault; snapshot.zero_wait_mask|=current_wait;
    for(i=0;i<4;++i) {
        uint8_t bit=(uint8_t)(1U<<i);
        snapshot.hip_age_ms[i]=add_age(snapshot.hip_age_ms[i],waiting);
        if(snapshot.hip_age_ms[i]>MC02_FEEDBACK_MAX_AGE_MS ||
           !(snapshot.reference_mask&bit) || (snapshot.joint_fault_mask&bit) ||
           (snapshot.zero_wait_mask&bit)) {
            snapshot.hip_position_valid_mask&=(uint8_t)~bit;
            snapshot.hip_velocity_valid_mask&=(uint8_t)~bit;
            snapshot.hip_model_valid_mask&=(uint8_t)~bit;
        }
        if(!finite_value(snapshot.hip_position_rad[i]) || !finite_value(snapshot.hip_velocity_rad_s[i]))
            snapshot.hip_model_valid_mask&=(uint8_t)~bit;
    }
    for(i=0;i<2;++i) {
        uint8_t bit=(uint8_t)(1U<<i);
        snapshot.wheel_age_ms[i]=add_age(snapshot.wheel_age_ms[i],waiting);
        snapshot.wheel_command_age_ms[i]=add_age(snapshot.wheel_command_age_ms[i],waiting);
        if(snapshot.wheel_age_ms[i]>MC02_FEEDBACK_MAX_AGE_MS) {
            snapshot.wheel_valid_mask&=(uint8_t)~bit; snapshot.wheel_model_valid_mask&=(uint8_t)~bit;
        }
        if(!finite_value(snapshot.wheel_velocity_rad_s[i])) snapshot.wheel_model_valid_mask&=(uint8_t)~bit;
        if(!finite_value(snapshot.previous_wheel_torque_nm[i])) snapshot.previous_torque_valid_mask&=(uint8_t)~bit;
    }
    if(snapshot.imu_valid) flags|=MC02_FULL_FLAG_IMU_VALID;
    if(snapshot.valid && snapshot.sequence && waiting<=20U && elapsed_us<=now_us &&
       snapshot.imu_valid && snapshot.hip_position_scale_confirmed &&
       snapshot.hip_position_valid_mask==15 && snapshot.hip_velocity_valid_mask==15 &&
       snapshot.hip_model_valid_mask==15 && snapshot.wheel_valid_mask==3 &&
       snapshot.wheel_model_valid_mask==3 && snapshot.previous_torque_valid_mask==3 &&
       !snapshot.dm_fault_mask && !snapshot.joint_fault_mask && snapshot.reference_mask==15 &&
       !snapshot.zero_wait_mask) flags|=MC02_FULL_FLAG_VALID;
    if(remote.hip_output_enabled) flags|=MC02_FULL_FLAG_HIP_ENABLED;
    if(remote.wheel_output_enabled) flags|=MC02_FULL_FLAG_WHEEL_ENABLED;
    /* A DBUS frame may arrive after the caller captured now_ms. */
    if(remote.online && (int32_t)(now_ms-remote.last_rx_ms)<=(int32_t)MC02_RC_TIMEOUT_MS)
        flags|=MC02_FULL_FLAG_RC_ONLINE;
    if(remote.rl_requested) flags|=MC02_FULL_FLAG_RL_REQUESTED;
    memset(out,0,MC02_LINK_FULL_FRAME_SIZE);
    out[0]=0x57; out[1]=0x4c; out[2]=2; out[3]=MC02_LINK_FULL_STATE;
    put16(out+4,MC02_LINK_FULL_PAYLOAD_SIZE); put32(out+6,session); put32(out+10,sequence);
    put64(out+14,stamp); put16(out+22,crc16(out,22)); p=out+24;
    put32(p,remote.mode_epoch); put32(p+4,snapshot.zero_epoch); put32(p+8,snapshot.sequence); put16(p+12,flags);
    p[14]=snapshot.hip_position_valid_mask; p[15]=snapshot.hip_velocity_valid_mask;
    p[16]=snapshot.hip_model_valid_mask; p[17]=snapshot.wheel_valid_mask;
    p[18]=snapshot.wheel_model_valid_mask; p[19]=snapshot.previous_torque_valid_mask;
    p[20]=snapshot.dm_fault_mask; p[21]=snapshot.joint_fault_mask;
    p[22]=snapshot.reference_mask; p[23]=snapshot.zero_wait_mask;
    age16(p+24,snapshot.imu_age_ms);
    for(i=0;i<4;++i) age16(p+26+2*i,snapshot.hip_age_ms[i]);
    for(i=0;i<2;++i) {
        age16(p+34+2*i,snapshot.wheel_age_ms[i]); age16(p+38+2*i,snapshot.wheel_command_age_ms[i]);
    }
    age16(p+42,waiting);
    floats(p+44,snapshot.quaternion_wxyz,4); floats(p+60,snapshot.rpy_rad,3);
    floats(p+72,snapshot.gyro_body_rad_s,3); floats(p+84,snapshot.accel_body_m_s2,3);
    floats(p+96,snapshot.gravity_body,3); floats(p+108,snapshot.hip_position_rad,4);
    floats(p+124,snapshot.hip_velocity_rad_s,4); floats(p+140,snapshot.wheel_velocity_rad_s,2);
    floats(p+148,snapshot.previous_wheel_torque_nm,2);
    put16(out+24+MC02_LINK_FULL_PAYLOAD_SIZE,crc16(out,24+MC02_LINK_FULL_PAYLOAD_SIZE));
    return MC02_LINK_FULL_FRAME_SIZE;
}
uint16_t MC02_FullState_BuildFrame(uint32_t session,uint32_t sequence,
    uint64_t now_us,uint32_t now_ms,uint8_t *out,uint16_t capacity)
{ return build_full(session,sequence,now_us,now_ms,out,capacity,0); }

static uint16_t build_legs(uint32_t session,uint32_t sequence,
    uint64_t now_us,uint32_t now_ms,uint8_t *out,uint16_t capacity,MC02_RemoteState *remote_copy)
{
    MC02_HipControlState hip; uint8_t *p; int32_t delta;
    if(!out || capacity<MC02_LINK_LEGS_FRAME_SIZE) return 0;
    if(!build_full(session,sequence,now_us,now_ms,out,capacity,remote_copy)) return 0;
    taskENTER_CRITICAL(); memcpy(&hip,(const void *)&MC02_HipControl,sizeof(hip)); taskEXIT_CRITICAL();
    p=out+24+MC02_LINK_FULL_PAYLOAD_SIZE;
    memset(p,0,40); put32(p,hip.command_sequence);
    delta=(int32_t)(now_ms-hip.last_control_ms);
    age16(p+4,delta>0 ? (uint32_t)delta : 0U);
    p[6]=hip.state;
    p[7]=(uint8_t)((hip.stance_ready?1U:0U)|(hip.rl_active?2U:0U)|((hip.saturated_mask&15U)<<4));
    floats(p+8,hip.requested_rad,4); floats(p+24,hip.target_rad,4);
    out[3]=MC02_LINK_LEGS_STATE; put16(out+4,MC02_LINK_LEGS_PAYLOAD_SIZE);
    put16(out+22,crc16(out,22));
    put16(out+24+MC02_LINK_LEGS_PAYLOAD_SIZE,crc16(out,24+MC02_LINK_LEGS_PAYLOAD_SIZE));
    return MC02_LINK_LEGS_FRAME_SIZE;
}
uint16_t MC02_LegsState_BuildFrame(uint32_t session,uint32_t sequence,
    uint64_t now_us,uint32_t now_ms,uint8_t *out,uint16_t capacity)
{ return build_legs(session,sequence,now_us,now_ms,out,capacity,0); }

uint16_t MC02_TorqueState_BuildFrame(uint32_t session,uint32_t sequence,
    uint64_t now_us,uint32_t now_ms,uint8_t *out,uint16_t capacity)
{
    MC02_HipControlState hip; uint8_t *p; int32_t delta;
    if(!out || capacity<MC02_LINK_LEGS_FRAME_SIZE) return 0;
    if(!MC02_FullState_BuildFrame(session,sequence,now_us,now_ms,out,capacity)) return 0;
    taskENTER_CRITICAL(); memcpy(&hip,(const void *)&MC02_HipControl,sizeof(hip)); taskEXIT_CRITICAL();
    p=out+24+MC02_LINK_FULL_PAYLOAD_SIZE;
    memset(p,0,40); put32(p,hip.command_sequence);
    delta=(int32_t)(now_ms-hip.last_control_ms);
    age16(p+4,delta>0 ? (uint32_t)delta : 0U);
    p[6]=hip.state;
    p[7]=(uint8_t)((hip.stance_ready?1U:0U)|(hip.rl_active?2U:0U)|(hip.torque_active?4U:0U)|((hip.saturated_mask&15U)<<4));
    floats(p+8,hip.requested_torque_nm,4); floats(p+24,hip.model_torque_nm,4);
    out[3]=MC02_LINK_TORQUE_STATE; put16(out+4,MC02_LINK_LEGS_PAYLOAD_SIZE);
    put16(out+22,crc16(out,22));
    put16(out+24+MC02_LINK_LEGS_PAYLOAD_SIZE,crc16(out,24+MC02_LINK_LEGS_PAYLOAD_SIZE));
    return MC02_LINK_LEGS_FRAME_SIZE;
}


uint16_t MC02_LengthState_BuildFrame(uint32_t session,uint32_t sequence,
    uint64_t now_us,uint32_t now_ms,uint8_t *out,uint16_t capacity)
{
    MC02_RemoteState remote; uint8_t *p; unsigned i; int32_t elapsed;
    if(!out || capacity<MC02_LINK_LENGTH_FRAME_SIZE) return 0;
    /* One RC snapshot owns flags, mode epoch, channels (including the dial),
     * age and sequence, even if DBUS updates immediately after the critical section. */
    if(!build_legs(session,sequence,now_us,now_ms,out,capacity,&remote)) return 0;
    p=out+24+MC02_LINK_LEGS_PAYLOAD_SIZE;
    for(i=0;i<MC02_LINK_LENGTH_RC_CHANNELS;++i) put16(p+2*i,(uint16_t)remote.channels[i]);
    elapsed=(int32_t)(now_ms-remote.last_rx_ms);
    age16(p+10,remote.online ? (elapsed>0 ? (uint32_t)elapsed : 0U) : 65535U);
    put32(p+12,remote.frames);
    out[3]=MC02_LINK_LENGTH_STATE; put16(out+4,MC02_LINK_LENGTH_PAYLOAD_SIZE);
    put16(out+22,crc16(out,22));
    put16(out+24+MC02_LINK_LENGTH_PAYLOAD_SIZE,crc16(out,24+MC02_LINK_LENGTH_PAYLOAD_SIZE));
    return MC02_LINK_LENGTH_FRAME_SIZE;
}
