#include "mc02_wheel_control.h"
#include "mc02_wheel_torque.h"
#include "mc02_control_config.h"
#include "mc02_command.h"
#include "mc02_link_engine.h"
#include "mc02_feedback.h"
#include "mc02_joint_state.h"
#include "mc02_hip_control.h"
#include "mc02_remote.h"
#include "app_motor.h"
#include "FreeRTOS.h"
#include "task.h"
#include <float.h>
#include <string.h>

volatile MC02_WheelControlState MC02_WheelControl;
static MC02_CommandState command;
static MC02_FeedbackState feedback;
static uint32_t pending_mask[2],batch_at,last_poll_ms,last_submit_ms,active_session;
static uint64_t batch_expires_us;
static uint8_t owned;
static FDCAN_HandleTypeDef *bus(unsigned wheel) { return wheel ? &hfdcan1 : &hfdcan2; }
static int finite_value(float value) { return value==value && value<=FLT_MAX && value>=-FLT_MAX; }
static uint32_t age(uint32_t now,uint32_t stamp)
{ int32_t delta=(int32_t)(now-stamp); return delta>0 ? (uint32_t)delta : 0U; }
static int fresh(uint32_t source,uint32_t waited,uint32_t limit)
{ return source<=limit && waited<=limit-source; }
static uint32_t saturate_us(uint64_t value) { return value>0xffffffffU ? 0xffffffffU : (uint32_t)value; }
/* All helpers run inside the outer chassis critical section. */
static void record_can_fault(unsigned wheel,uint8_t stage,uint32_t now,uint8_t request_status)
{
    FDCAN_HandleTypeDef *can=bus(wheel);
    MC02_WheelControl.can_fault_stage=stage;
    MC02_WheelControl.can_fault_wheel=(uint8_t)wheel;
    MC02_WheelControl.can_fault_request_status=request_status;
    MC02_WheelControl.can_fault_ms=now;
    MC02_WheelControl.can_fault_mask=pending_mask[wheel];
    MC02_WheelControl.can_fault_txbrp=can->Instance->TXBRP;
    MC02_WheelControl.can_fault_txbto=can->Instance->TXBTO;
    MC02_WheelControl.can_fault_txbcf=can->Instance->TXBCF;
    MC02_WheelControl.can_fault_ecr=can->Instance->ECR;
    MC02_WheelControl.can_fault_psr=can->Instance->PSR;
    MC02_WheelControl.can_fault_hal_error=can->ErrorCode;
}
static void cancel_batch(void)
{
    for(unsigned i=0;i<2;++i) {
        if(pending_mask[i] && HAL_FDCAN_IsTxBufferMessagePending(bus(i),pending_mask[i]))
            (void)HAL_FDCAN_AbortTxRequest(bus(i),pending_mask[i]);
        pending_mask[i]=0;
    }
}
static int batch_status(uint32_t now)
{
    int waiting=0,had_pending=0; unsigned first_waiting=0;
    for(unsigned i=0;i<2;++i) if(pending_mask[i]) {
        had_pending=1;
        if(HAL_FDCAN_IsTxBufferMessagePending(bus(i),pending_mask[i])) {
            if(!waiting) first_waiting=i;
            waiting=1;
        }
        else if(!(bus(i)->Instance->TXBTO&pending_mask[i])) {
            record_can_fault(i,MC02_WHEEL_CAN_FAULT_NO_ACK,now,0); return -1;
        }
        else pending_mask[i]=0;
    }
    if(waiting && (uint32_t)(now-batch_at)>MC02_WHEEL_CAN_TIMEOUT_MS) {
        record_can_fault(first_waiting,MC02_WHEEL_CAN_FAULT_TIMEOUT,now,0); return -1;
    }
    if(!waiting && had_pending) ++MC02_WheelControl.confirmed_batches;
    return waiting ? 0 : 1;
}
static void stop(uint8_t reason,int reject_run)
{
    MC02_WheelTorqueResult result;
    cancel_batch();
    (void)MC02_RemoteCore_SetWheelControl(0,0);
    if(owned) {
        for(unsigned i=0;i<2;++i) {
            if(!MC02_WheelTorque_Submit((uint8_t)i,0,&result)) ++MC02_WheelControl.tx_errors;
            else {
                MC02_WheelControl.submitted_motor_nm[i]=result.motor_output_nm;
                MC02_WheelControl.submitted_current[i]=result.current_code;
            }
        }
        ++MC02_WheelControl.zero_batches; ++MC02_WheelControl.stops;
        if(reason==MC02_WHEEL_STOP_EXPIRED) ++MC02_WheelControl.expiry_zero_count;
    }
    owned=0; MC02_WheelControl.owned=0;
    MC02_WheelControl.state=MC02_WHEEL_STOPPED; MC02_WheelControl.stop_reason=reason;
    MC02_WheelControl.gate_reason=reason; MC02_WheelControl.remaining_us=0;
    MC02_WheelControl.requested_model_nm[0]=MC02_WheelControl.requested_model_nm[1]=0;
    if(reject_run) MC02_RemoteCore_StopRun(reason==MC02_WHEEL_STOP_CAN ? MC02_REASON_CAN_ERROR : MC02_REASON_ANGLE_STATUS);
    /* Zero frames are deliberately not retained as owned pending requests:
     * remote's periodic zero fallback now owns this path, and FIFO preserves
     * ordering ahead of any subsequent authorized RUN batch. */
}
static uint8_t gate(uint32_t now,uint64_t now_us)
{
    uint32_t waited=age(now,feedback.sample_time_ms);
    if(!MC02_WheelControl.config_valid) return MC02_WHEEL_STOP_CONFIG;
    if(command.stop_pending) return MC02_WHEEL_STOP_REQUEST;
    if(!MC02_Link.connected || (MC02_Link.profile!=5 && MC02_Link.profile!=7 && MC02_Link.profile!=8 && MC02_Link.profile!=9) || command.session!=MC02_Link.session)
        return MC02_WHEEL_STOP_LINK;
    if(owned && active_session!=MC02_Link.session) return MC02_WHEEL_STOP_LINK;
    if(!command.valid) return command.last_reject_reason==MC02_COMMAND_REASON_EXPIRED ?
        MC02_WHEEL_STOP_EXPIRED : MC02_WHEEL_STOP_COMMAND;
    if(command.mode!=MC02_COMMAND_RUN) return MC02_WHEEL_STOP_COMMAND;
    if(now_us>=command.expires_us) return MC02_WHEEL_STOP_EXPIRED;
    if(command.reference_sample_time_us>now_us) return MC02_WHEEL_STOP_COMMAND;
    if(!MC02_Remote.online || MC02_Remote.mode!=MC02_MODE_RL || !MC02_Remote.rl_requested ||
       age(now,MC02_Remote.last_rx_ms)>MC02_RC_TIMEOUT_MS) return MC02_WHEEL_STOP_REMOTE;
    if(command.mode_epoch!=MC02_Remote.mode_epoch || command.zero_epoch!=MC02_Joints.zero_epoch ||
       feedback.zero_epoch!=command.zero_epoch) return MC02_WHEEL_STOP_EPOCH;
    if(owned && (MC02_WheelControl.mode_epoch!=command.mode_epoch ||
       MC02_WheelControl.zero_epoch!=command.zero_epoch)) return MC02_WHEEL_STOP_EPOCH;
    if(!feedback.valid || !feedback.imu_valid || feedback.hip_model_valid_mask!=15 ||
       feedback.wheel_model_valid_mask!=3 || feedback.previous_torque_valid_mask!=3 ||
       feedback.dm_fault_mask || MC02_Joints.tracking_mask!=15 || MC02_Joints.reference_mask!=15 ||
       MC02_Joints.fault_mask || MC02_Joints.zero_wait_mask || waited>20U ||
       !fresh(feedback.imu_age_ms,waited,20U)) return MC02_WHEEL_STOP_FEEDBACK;
    for(unsigned i=0;i<4;++i)
        if(!fresh(feedback.hip_age_ms[i],waited,MC02_FEEDBACK_MAX_AGE_MS)) return MC02_WHEEL_STOP_FEEDBACK;
    for(unsigned i=0;i<2;++i) {
        if(!fresh(feedback.wheel_age_ms[i],waited,MC02_FEEDBACK_MAX_AGE_MS)) return MC02_WHEEL_STOP_FEEDBACK;
        if(!finite_value(command.wheel_torque_nm[i]) || command.wheel_torque_nm[i]>MC02_WHEEL_TORQUE_LIMIT_NM ||
           command.wheel_torque_nm[i]<-MC02_WHEEL_TORQUE_LIMIT_NM) return MC02_WHEEL_STOP_COMMAND;
    }
    if((MC02_Link.profile==7 || MC02_Link.profile==9) && (!command.hip_targets_valid || !MC02_HipControl.rl_active))
        return MC02_WHEEL_STOP_HIP;
    if(MC02_Link.profile==8 && (!command.hip_torque_valid || !MC02_HipControl.torque_active))
        return MC02_WHEEL_STOP_HIP;
    if(MC02_HipControl.state!=MC02_HIP_RUNNING ||
       !((MC02_Link.profile==7 || MC02_Link.profile==8 || MC02_Link.profile==9) ? MC02_HipControl.stance_ready : MC02_HipControl.target_reached) ||
       !MC02_Remote.hip_output_enabled || MC02_HipControl.mode_epoch!=command.mode_epoch ||
       MC02_HipControl.zero_epoch!=command.zero_epoch) return MC02_WHEEL_STOP_HIP;
    return MC02_WHEEL_STOP_NONE;
}
void MC02_WheelControl_Init(void)
{
    memset((void *)&MC02_WheelControl,0,sizeof(MC02_WheelControl));
    memset(pending_mask,0,sizeof(pending_mask)); owned=0; last_poll_ms=last_submit_ms=batch_at=0;
    batch_expires_us=0; active_session=0;
    MC02_WheelControl.config_valid=1;
    for(unsigned i=0;i<2;++i) if(MC02_WheelModelSign[i]!=1 && MC02_WheelModelSign[i]!=-1)
        MC02_WheelControl.config_valid=0;
}
void MC02_WheelControl_Poll(uint32_t now)
{
    uint64_t now_us; uint8_t reason; int status; MC02_WheelTorqueResult result;
    taskENTER_CRITICAL();
    if(MC02_COMM_TEST_ONLY) {
        if(owned) stop(MC02_WHEEL_STOP_CONFIG,0);
        else (void)MC02_RemoteCore_SetWheelControl(0,0);
        MC02_WheelControl.state=MC02_WHEEL_IDLE;
        MC02_WheelControl.gate_reason=MC02_WHEEL_STOP_CONFIG;
        taskEXIT_CRITICAL();
        return;
    } else {
    now_us=MC02_LinkEngine_NowUs(now);
    (void)MC02_Command_GetSnapshot(&command); (void)MC02_Feedback_GetSnapshot(&feedback);
    if(owned && (uint32_t)(now-last_poll_ms)>20U) {
        stop(MC02_WHEEL_STOP_TIMING,1); last_poll_ms=now; taskEXIT_CRITICAL(); return;
    }
    last_poll_ms=now; reason=gate(now,now_us); MC02_WheelControl.gate_reason=reason;
    if(reason) {
        if(owned) stop(reason,0);
        else if(MC02_WheelControl.state!=MC02_WHEEL_STOPPED) MC02_WheelControl.state=MC02_WHEEL_WAIT_RUN;
        taskEXIT_CRITICAL(); return;
    }
    if(owned) {
        /* New UART requests cannot renew a CAN frame that is still queued.
         * Check the original batch's deadline before considering its successor. */
        if(now_us>=batch_expires_us) {
            int old_pending=0;
            for(unsigned i=0;i<2;++i) if(pending_mask[i] &&
                HAL_FDCAN_IsTxBufferMessagePending(bus(i),pending_mask[i])) old_pending=1;
            if(old_pending) {
                stop(MC02_WHEEL_STOP_EXPIRED,0); taskEXIT_CRITICAL(); return;
            }
        }
        status=batch_status(now);
        if(status<0) { ++MC02_WheelControl.tx_errors; stop(MC02_WHEEL_STOP_CAN,1); taskEXIT_CRITICAL(); return; }
        /* Even an already-transmitted frame keeps torque at the C620 until
         * replaced. Its source expiry takes priority over the 5 ms cadence. */
        if(!status || (now_us<batch_expires_us &&
           (uint32_t)(now-last_submit_ms)<MC02_WHEEL_CONTROL_PERIOD_MS)) {
            taskEXIT_CRITICAL(); return;
        }
    } else {
        if(!MC02_RemoteCore_SetWheelControl(1,1)) { taskEXIT_CRITICAL(); return; }
        owned=1; MC02_WheelControl.owned=1; ++MC02_WheelControl.starts;
        active_session=MC02_Link.session;
    }
    /* The same critical section covers current command validation, ownership,
     * both CAN submissions and metadata: a mailbox reset cannot interleave. */
    for(unsigned i=0;i<2;++i) {
        float motor=command.wheel_torque_nm[i]*(float)MC02_WheelModelSign[i];
        int submitted=MC02_WheelTorque_Submit((uint8_t)i,motor,&result);
        if(!submitted || result.request_status!=MC02_WHEEL_REQUEST_OK) {
            record_can_fault(i,submitted ? MC02_WHEEL_CAN_FAULT_REQUEST : MC02_WHEEL_CAN_FAULT_SUBMIT,
                             now,result.request_status);
            ++MC02_WheelControl.tx_errors; stop(MC02_WHEEL_STOP_CAN,1); taskEXIT_CRITICAL(); return;
        }
        pending_mask[i]=result.tx_buffer;
        MC02_WheelControl.requested_model_nm[i]=command.wheel_torque_nm[i];
        MC02_WheelControl.submitted_motor_nm[i]=result.motor_output_nm;
        MC02_WheelControl.submitted_current[i]=result.current_code;
    }
    batch_at=last_submit_ms=now;
    batch_expires_us=command.expires_us;
    MC02_WheelControl.last_control_ms=now; ++MC02_WheelControl.cycles;
    MC02_WheelControl.state=MC02_WHEEL_RUNNING; MC02_WheelControl.stop_reason=MC02_WHEEL_STOP_NONE;
    MC02_WheelControl.command_sequence=command.sequence;
    MC02_WheelControl.mode_epoch=command.mode_epoch; MC02_WheelControl.zero_epoch=command.zero_epoch;
    MC02_WheelControl.expires_us=command.expires_us;
    MC02_WheelControl.execution_age_us=saturate_us(now_us-command.reference_sample_time_us);
    MC02_WheelControl.remaining_us=saturate_us(command.expires_us-now_us);
    taskEXIT_CRITICAL();
    }
}
