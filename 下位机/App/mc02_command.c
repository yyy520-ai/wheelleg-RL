#include "mc02_command.h"
#include "mc02_control_config.h"
#include "mc02_feedback.h"
#include "mc02_joint_state.h"
#include "mc02_remote.h"
#include "FreeRTOS.h"
#include "task.h"
#include <float.h>
#include <string.h>

typedef char command_float_must_be_32_bits[sizeof(float)==4 ? 1 : -1];
typedef struct {
    uint32_t sequence,mode_epoch,zero_epoch;
    uint64_t sample_time_us;
    uint8_t seen,valid;
} StateReference;
volatile MC02_CommandState MC02_Command;
static StateReference references[8];
static StateReference last_accepted_reference;
static uint64_t last_accepted_expires_us;
static unsigned next_reference;
static MC02_FeedbackState feedback;
static MC02_RemoteState remote;
static uint32_t current_zero;
static uint8_t current_tracking,current_reference,current_fault,current_wait;
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0]|((uint16_t)p[1]<<8)); }
static uint32_t get32(const uint8_t *p)
{ return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static uint64_t get64(const uint8_t *p) { return (uint64_t)get32(p)|((uint64_t)get32(p+4)<<32); }
static float get_float(const uint8_t *p) { uint32_t bits=get32(p); float v; memcpy(&v,&bits,4); return v; }
static int finite_value(float v) { return v==v && v<=FLT_MAX && v>=-FLT_MAX; }
static uint32_t age(uint32_t now,uint32_t then)
{ int32_t delta=(int32_t)(now-then); return delta>0 ? (uint32_t)delta : 0; }
static int fresh(uint32_t source_age,uint32_t waited,uint32_t limit)
{ return source_age<=limit && waited<=limit-source_age; }
static uint32_t saturated_us(uint64_t value)
{ return value>UINT32_MAX ? UINT32_MAX : (uint32_t)value; }
/* Caller owns critical section. Only actual local epoch changes reset this
 * history; rejected packets and parser resets must not reopen old references. */
static void check_order_epochs(uint32_t mode_epoch,uint32_t zero_epoch)
{
    if(last_accepted_reference.seen &&
       (last_accepted_reference.mode_epoch!=mode_epoch || last_accepted_reference.zero_epoch!=zero_epoch)) {
        memset(&last_accepted_reference,0,sizeof(last_accepted_reference));
        last_accepted_expires_us=0;
    }
}
/* Caller owns critical section. Preserve source/sequence for postmortem debug. */
static void clear_command(uint8_t reason)
{
    if(MC02_Command.valid) ++MC02_Command.invalidated_count;
    MC02_Command.valid=0; MC02_Command.wheel_torque_nm[0]=MC02_Command.wheel_torque_nm[1]=0;
    MC02_Command.hip_targets_valid=MC02_Command.hip_torque_valid=0;
    MC02_Command.last_remaining_us=0;
    MC02_Command.last_reject_reason=reason;
}
void MC02_Command_Invalidate(uint8_t reason)
{
    taskENTER_CRITICAL();
    clear_command(reason); memset(references,0,sizeof(references)); next_reference=0;
    taskEXIT_CRITICAL();
}
void MC02_Command_Init(uint32_t session)
{
    MC02_Command_Invalidate(MC02_COMMAND_REASON_LINK_RESET);
    taskENTER_CRITICAL();
    MC02_Command.session=session;
    memset(&last_accepted_reference,0,sizeof(last_accepted_reference)); last_accepted_expires_us=0;
    MC02_Command.last_coverage_gap_us=0;
    taskEXIT_CRITICAL();
}
void MC02_Command_RecordState(uint32_t sequence,uint64_t sample_time_us,
                             uint32_t mode_epoch,uint32_t zero_epoch,uint8_t valid)
{
    StateReference *r;
    taskENTER_CRITICAL();
    r=&references[next_reference]; next_reference=(next_reference+1U)%8U;
    r->sequence=sequence; r->sample_time_us=sample_time_us;
    r->mode_epoch=mode_epoch; r->zero_epoch=zero_epoch; r->valid=(uint8_t)(valid!=0); r->seen=1;
    taskEXIT_CRITICAL();
}
static void read_context(void)
{
    taskENTER_CRITICAL();
    (void)MC02_Feedback_GetSnapshot(&feedback); remote=MC02_Remote;
    current_zero=MC02_Joints.zero_epoch; current_tracking=MC02_Joints.tracking_mask;
    current_reference=MC02_Joints.reference_mask; current_fault=MC02_Joints.fault_mask;
    current_wait=MC02_Joints.zero_wait_mask;
    taskEXIT_CRITICAL();
}
static uint8_t context_reason(uint32_t mode_epoch,uint32_t zero_epoch,uint32_t now_ms)
{
    unsigned i; uint32_t waited=age(now_ms,feedback.sample_time_ms);
    if(remote.mode_epoch!=mode_epoch || current_zero!=zero_epoch || feedback.zero_epoch!=zero_epoch)
        return MC02_COMMAND_REASON_EPOCH;
    if(!remote.online || remote.mode!=MC02_MODE_RL || !remote.rl_requested ||
       age(now_ms,remote.last_rx_ms)>MC02_RC_TIMEOUT_MS) return MC02_COMMAND_REASON_REMOTE;
    if(!feedback.valid || !feedback.imu_valid || feedback.hip_model_valid_mask!=15 ||
       feedback.wheel_model_valid_mask!=3 || feedback.previous_torque_valid_mask!=3 ||
       feedback.dm_fault_mask || current_tracking!=15 || current_reference!=15 ||
       current_fault || current_wait || waited>20 || !fresh(feedback.imu_age_ms,waited,20))
        return MC02_COMMAND_REASON_FEEDBACK;
    for(i=0;i<4;++i) if(!fresh(feedback.hip_age_ms[i],waited,50)) return MC02_COMMAND_REASON_FEEDBACK;
    for(i=0;i<2;++i) if(!fresh(feedback.wheel_age_ms[i],waited,50)) return MC02_COMMAND_REASON_FEEDBACK;
    return MC02_COMMAND_REASON_NONE;
}
static int reject(uint8_t reason)
{
    taskENTER_CRITICAL(); ++MC02_Command.rejected_count; clear_command(reason); taskEXIT_CRITICAL();
    return 0;
}
static int receive_command(uint32_t sequence,const uint8_t *p,uint16_t length,
                           uint64_t now_us,uint32_t now_ms,uint8_t legs)
{
    unsigned i; uint8_t mode,reason,found=0; uint16_t ttl;
    uint32_t ref_sequence,mode_epoch,zero_epoch; uint64_t sample,expires; float torque[2];
    float hip[4]={0,0,0,0};
    if(!p || length!=(legs ? MC02_LEGS_COMMAND_PAYLOAD_SIZE : MC02_COMMAND_PAYLOAD_SIZE))
        return reject(MC02_COMMAND_REASON_LENGTH);
    mode=p[14]; torque[0]=get_float(p+16); torque[1]=get_float(p+20);
    if(mode>MC02_COMMAND_RUN) return reject(MC02_COMMAND_REASON_MODE);
    if(MC02_COMM_TEST_ONLY && mode==MC02_COMMAND_RUN) return reject(MC02_COMMAND_REASON_COMM_TEST_ONLY);
    if(!finite_value(torque[0]) || !finite_value(torque[1]) ||
       torque[0]>2.8f || torque[0]<-2.8f || torque[1]>2.8f || torque[1]<-2.8f)
        return reject(MC02_COMMAND_REASON_TORQUE);
    if(legs) for(i=0;i<4;++i) {
        float limit=legs==2 ? MC02_HIP_TORQUE_LIMIT_NM : MC02_HIP_RL_TARGET_LIMIT_RAD;
        hip[i]=get_float(p+32+4*i);
        if(!finite_value(hip[i]) || hip[i]>limit ||
           hip[i]<-limit || (mode==MC02_COMMAND_STOP && hip[i]!=0))
            return reject(MC02_COMMAND_REASON_HIP_TARGET);
    }
    if(mode==MC02_COMMAND_STOP) {
        if(torque[0]!=0 || torque[1]!=0) return reject(MC02_COMMAND_REASON_TORQUE);
        taskENTER_CRITICAL();
        clear_command(MC02_COMMAND_REASON_NONE);
        MC02_Command.sequence=sequence; MC02_Command.mode=mode; MC02_Command.reason=p[15];
        MC02_Command.stop_pending=1; ++MC02_Command.stopped_count; ++MC02_Command.accepted_count;
        taskEXIT_CRITICAL();
        return 1;
    }
    if(MC02_Command.stop_pending) return reject(MC02_COMMAND_REASON_STOP_PENDING);
    ttl=get16(p+12); if(ttl<1 || ttl>30) return reject(MC02_COMMAND_REASON_TTL);
    ref_sequence=get32(p); sample=get64(p+4); mode_epoch=get32(p+24); zero_epoch=get32(p+28);
    for(i=0;i<8;++i) {
        const StateReference *r=&references[i];
        if(r->seen && r->valid && r->sequence==ref_sequence && r->sample_time_us==sample &&
           r->mode_epoch==mode_epoch && r->zero_epoch==zero_epoch) { found=1; break; }
    }
    if(!found) return reject(MC02_COMMAND_REASON_REFERENCE);
    taskENTER_CRITICAL();
    MC02_Command.last_reference_age_us=sample>now_us ? UINT32_MAX : saturated_us(now_us-sample);
    taskEXIT_CRITICAL();
    if(sample>now_us || now_us-sample>=(uint64_t)ttl*1000U) {
        if(sample<=now_us) { taskENTER_CRITICAL(); ++MC02_Command.late_rejected_count; taskEXIT_CRITICAL(); }
        return reject(MC02_COMMAND_REASON_EXPIRED);
    }
    expires=sample+(uint64_t)ttl*1000U;
    /* Publish only while the validated mode/epoch snapshot is still current;
     * chassis mode transitions use this same critical section. */
    taskENTER_CRITICAL();
    read_context(); reason=context_reason(mode_epoch,zero_epoch,now_ms);
    if(reason) { taskEXIT_CRITICAL(); return reject(reason); }
    check_order_epochs(remote.mode_epoch,current_zero);
    if(last_accepted_reference.seen &&
       ((int32_t)(ref_sequence-last_accepted_reference.sequence)<=0 ||
        sample<=last_accepted_reference.sample_time_us)) {
        ++MC02_Command.reference_order_rejections;
        taskEXIT_CRITICAL(); return reject(MC02_COMMAND_REASON_REFERENCE_ORDER);
    }
    MC02_Command.last_coverage_gap_us=(last_accepted_reference.seen && now_us>last_accepted_expires_us) ?
        saturated_us(now_us-last_accepted_expires_us) : 0;
    if(MC02_Command.last_coverage_gap_us) ++MC02_Command.coverage_gap_count;
    if(MC02_Command.last_coverage_gap_us>MC02_Command.max_coverage_gap_us)
        MC02_Command.max_coverage_gap_us=MC02_Command.last_coverage_gap_us;
    last_accepted_reference.sequence=ref_sequence; last_accepted_reference.sample_time_us=sample;
    last_accepted_reference.mode_epoch=mode_epoch; last_accepted_reference.zero_epoch=zero_epoch;
    last_accepted_reference.seen=1; last_accepted_expires_us=expires;
    MC02_Command.last_accepted_age_us=saturated_us(now_us-sample);
    if(MC02_Command.last_accepted_age_us>MC02_Command.max_accepted_age_us)
        MC02_Command.max_accepted_age_us=MC02_Command.last_accepted_age_us;
    MC02_Command.last_remaining_us=saturated_us(expires-now_us);
    MC02_Command.sequence=sequence; MC02_Command.reference_sequence=ref_sequence;
    MC02_Command.reference_sample_time_us=sample; MC02_Command.expires_us=expires;
    MC02_Command.mode_epoch=mode_epoch; MC02_Command.zero_epoch=zero_epoch;
    MC02_Command.wheel_torque_nm[0]=torque[0]; MC02_Command.wheel_torque_nm[1]=torque[1];
    for(i=0;i<4;++i) {
        MC02_Command.hip_target_rad[i]=legs==1 ? hip[i] : 0;
        MC02_Command.hip_torque_nm[i]=legs==2 ? hip[i] : 0;
    }
    MC02_Command.hip_targets_valid=(uint8_t)(legs==1);
    MC02_Command.hip_torque_valid=(uint8_t)(legs==2);
    MC02_Command.valid_for_ms=ttl; MC02_Command.mode=mode; MC02_Command.reason=p[15];
    MC02_Command.valid=1; MC02_Command.last_reject_reason=MC02_COMMAND_REASON_NONE;
    ++MC02_Command.accepted_count;
    taskEXIT_CRITICAL();
    return 1;
}
int MC02_Command_Receive(uint32_t sequence,const uint8_t *p,uint16_t length,
                         uint64_t now_us,uint32_t now_ms)
{ return receive_command(sequence,p,length,now_us,now_ms,0); }
int MC02_Command_ReceiveLegs(uint32_t sequence,const uint8_t *p,uint16_t length,
                             uint64_t now_us,uint32_t now_ms)
{ return receive_command(sequence,p,length,now_us,now_ms,1); }
int MC02_Command_ReceiveTorque(uint32_t sequence,const uint8_t *p,uint16_t length,
                               uint64_t now_us,uint32_t now_ms)
{ return receive_command(sequence,p,length,now_us,now_ms,2); }
void MC02_Command_Poll(uint64_t now_us,uint32_t now_ms)
{
    uint8_t reason;
    taskENTER_CRITICAL();
    check_order_epochs(MC02_Remote.mode_epoch,MC02_Joints.zero_epoch);
    taskEXIT_CRITICAL();
    if(!MC02_Command.valid) return;
    if(now_us>=MC02_Command.expires_us) {
        taskENTER_CRITICAL(); ++MC02_Command.expired_count; clear_command(MC02_COMMAND_REASON_EXPIRED); taskEXIT_CRITICAL();
        return;
    }
    taskENTER_CRITICAL(); MC02_Command.last_remaining_us=saturated_us(MC02_Command.expires_us-now_us); taskEXIT_CRITICAL();
    read_context(); reason=context_reason(MC02_Command.mode_epoch,MC02_Command.zero_epoch,now_ms);
    if(reason) { taskENTER_CRITICAL(); clear_command(reason); taskEXIT_CRITICAL(); }
}
int MC02_Command_GetSnapshot(MC02_CommandState *out)
{
    if(!out) return 0;
    taskENTER_CRITICAL(); memcpy(out,(const void *)&MC02_Command,sizeof(*out)); taskEXIT_CRITICAL();
    return out->valid;
}
int MC02_Command_TakeStopRequest(void)
{
    int pending;
    taskENTER_CRITICAL(); pending=MC02_Command.stop_pending; MC02_Command.stop_pending=0; taskEXIT_CRITICAL();
    return pending;
}
