#include "mc02_hip_control.h"
#include "mc02_control_config.h"
#include "mc02_feedback.h"
#include "mc02_remote.h"
#include "mc02_command.h"
#include "mc02_link_engine.h"
#include "app_motor_config.h"
#include "hip_stance_pd.h"
#include "FreeRTOS.h"
#include "task.h"
#include <float.h>
#include <string.h>

volatile MC02_HipControlState MC02_HipControl;
static HipStancePD_Config config;
static HipStancePD_State pd;
static HipStancePD_Output output;
static MC02_FeedbackState feedback;
static MC02_CommandState command;
static uint64_t batch_expires_us;
static uint32_t active_session;
static uint32_t pending_mask[4],batch_at,enabled_at,enabled_count[4];
static uint8_t owned;

static int load_config(void)
{
    if(!MC02_HipPositionScaleConfirmed) return 0;
    config.kp=MC02_HIP_PD_KP; config.kd=MC02_HIP_PD_KD;
    config.torque_limit_nm=MC02_HIP_TORQUE_LIMIT_NM;
    config.target_rate_rad_s=MC02_HIP_TARGET_RATE_RAD_S;
    if(!(MC02_HipOutputNmToMit>0 && MC02_HipOutputNmToMit<=FLT_MAX &&
         MC02_HipOutputNmToMit*config.torque_limit_nm<=DM_3519_T_MAX)) return 0;
    for(unsigned i=0;i<4;++i) {
        if(MC02_HipModelSign[i]!=1 && MC02_HipModelSign[i]!=-1) return 0;
        config.model_to_motor_sign[i]=MC02_HipModelSign[i];
        config.command_per_output_nm[i]=MC02_HipOutputNmToMit;
    }
    return 1;
}
static void cancel_batch(void)
{
    for(unsigned i=0;i<4;++i) {
        if(pending_mask[i] && HAL_FDCAN_IsTxBufferMessagePending(MC02_Hips[i].CANx,pending_mask[i]))
            (void)HAL_FDCAN_AbortTxRequest(MC02_Hips[i].CANx,pending_mask[i]);
        pending_mask[i]=0;
    }
}
static int batch_status(uint32_t now)
{
    int waiting=0;
    for(unsigned i=0;i<4;++i) if(pending_mask[i]) {
        FDCAN_HandleTypeDef *can=MC02_Hips[i].CANx;
        if(HAL_FDCAN_IsTxBufferMessagePending(can,pending_mask[i])) waiting=1;
        else if(!(can->Instance->TXBTO & pending_mask[i])) return -1;
        else pending_mask[i]=0;
    }
    if(waiting && (uint32_t)(now-batch_at)>20U) return -1;
    return waiting ? 0 : 1;
}
static int send_batch(uint8_t enable,const float *torque,uint32_t now)
{
    int ok=1;
    taskENTER_CRITICAL();
    for(unsigned i=0;i<4;++i) {
        CANctrl *bus=MC02_Hips[i].CANx==&hfdcan1 ? &CAN1_Ctrl : &CAN2_Ctrl;
        if(enable) CAN_Cmd.DM_Motor_Enable(&MC02_Hips[i]);
        else CAN_Cmd.DM_SendData(&MC02_Hips[i],0,0,0,0,torque?torque[i]:0);
        if(bus->LastTxStatus!=HAL_OK) { ++MC02_HipControl.tx_errors; ok=0; break; }
        pending_mask[i]=bus->LastTxBuffer;
    }
    batch_at=now;
    taskEXIT_CRITICAL();
    return ok;
}
static void stop(uint8_t reason,int reject_run)
{
    taskENTER_CRITICAL();
    cancel_batch();
    if(owned) {
        for(unsigned i=0;i<4;++i) CAN_Cmd.DM_Motor_UnEnable(&MC02_Hips[i]);
        ++MC02_HipControl.stops;
    }
    owned=0; HipStancePD_Stop(&pd); MC02_HipControl.target_reached=0;
    MC02_HipControl.stance_ready=MC02_HipControl.rl_active=0;
    MC02_HipControl.torque_active=0;
    MC02_HipControl.command_sequence=0; batch_expires_us=0;
    memset((void *)MC02_HipControl.requested_rad,0,sizeof(MC02_HipControl.requested_rad));
    memset((void *)MC02_HipControl.requested_torque_nm,0,sizeof(MC02_HipControl.requested_torque_nm));
    (void)MC02_RemoteCore_SetHipControl(0,0);
    if(reject_run) MC02_RemoteCore_StopRun(reason==MC02_HIP_STOP_CAN ? MC02_REASON_CAN_ERROR : MC02_REASON_ANGLE_STATUS);
    memset((void *)MC02_HipControl.model_torque_nm,0,sizeof(MC02_HipControl.model_torque_nm));
    memset((void *)MC02_HipControl.motor_torque_command,0,sizeof(MC02_HipControl.motor_torque_command));
    MC02_HipControl.state=MC02_HIP_STOPPED; MC02_HipControl.stop_reason=reason;
    taskEXIT_CRITICAL();
}
void MC02_HipControl_Init(void)
{
    memset((void *)&MC02_HipControl,0,sizeof(MC02_HipControl));
    memset(pending_mask,0,sizeof(pending_mask)); owned=0; batch_expires_us=0; active_session=0;
    HipStancePD_Stop(&pd); MC02_HipControl.config_valid=(uint8_t)load_config();
}
static void poll(uint32_t now)
{
    if(MC02_COMM_TEST_ONLY) {
        taskENTER_CRITICAL();
        if(owned) stop(MC02_HIP_STOP_REMOTE,0);
        else (void)MC02_RemoteCore_SetHipControl(0,0);
        MC02_HipControl.state=MC02_HIP_IDLE; MC02_HipControl.target_reached=0;
        taskEXIT_CRITICAL();
        return;
    } else {
    uint32_t mode_epoch=MC02_Remote.mode_epoch,dt_ms;
    uint64_t now_us=MC02_LinkEngine_NowUs(now);
    float desired[4]={0,0,0,0};
    int use_rl=0;
    int status,all_enabled=1;
    if(!(MC02_Remote.online && MC02_Remote.mode==MC02_MODE_RL && MC02_Remote.rl_requested &&
         (uint32_t)(now-MC02_Remote.last_rx_ms)<=MC02_RC_TIMEOUT_MS)) {
        if(owned) stop(MC02_HIP_STOP_REMOTE,0);
        return;
    }
    if(!MC02_HipControl.config_valid) { MC02_HipControl.state=MC02_HIP_WAIT_CONFIG; return; }
    (void)MC02_Command_GetSnapshot(&command);
    use_rl=MC02_Link.connected && command.valid &&
        (((MC02_Link.profile==7 || MC02_Link.profile==9) && command.hip_targets_valid) ||
         (MC02_Link.profile==8 && command.hip_torque_valid)) &&
        command.mode==MC02_COMMAND_RUN && !command.stop_pending &&
        command.session==MC02_Link.session && command.mode_epoch==mode_epoch &&
        command.zero_epoch==MC02_HipControl.zero_epoch && now_us<command.expires_us;
    if(MC02_HipControl.rl_active) {
        int stale_pending=0;
        if(now_us>=batch_expires_us) for(unsigned i=0;i<4;++i)
            if(pending_mask[i] && HAL_FDCAN_IsTxBufferMessagePending(MC02_Hips[i].CANx,pending_mask[i]))
                stale_pending=1;
        if(!use_rl || active_session!=MC02_Link.session || stale_pending) {
            stop(MC02_HIP_STOP_COMMAND,1); return;
        }
    }
    (void)MC02_Feedback_GetSnapshot(&feedback);
    if(feedback.hip_model_valid_mask!=15 || feedback.dm_fault_mask ||
       (uint32_t)(now-feedback.sample_time_ms)>MC02_FEEDBACK_MAX_AGE_MS ||
       (owned && (feedback.zero_epoch!=MC02_HipControl.zero_epoch || mode_epoch!=MC02_HipControl.mode_epoch))) {
        if(owned) stop(MC02_HIP_STOP_FEEDBACK,1);
        else MC02_HipControl.state=MC02_HIP_WAIT_FEEDBACK;
        return;
    }
    for(unsigned i=0;i<4;++i) if(feedback.hip_state[i]>1) {
        if(owned) stop(MC02_HIP_STOP_FEEDBACK,1);
        else MC02_HipControl.state=MC02_HIP_WAIT_FEEDBACK;
        return;
    }
    if(!owned) {
        if(!MC02_RemoteCore_SetHipControl(1,0)) return;
        owned=1; MC02_HipControl.mode_epoch=mode_epoch; MC02_HipControl.zero_epoch=feedback.zero_epoch;
        MC02_HipControl.target_reached=0;
        MC02_HipControl.stop_reason=MC02_HIP_STOP_NONE; MC02_HipControl.state=MC02_HIP_PREPARING;
        /* Replace any cached MIT command with zero torque BEFORE FC enable. */
        if(!send_batch(0,0,now)) stop(MC02_HIP_STOP_CAN,1);
        return;
    }
    status=batch_status(now);
    if(status<0) { ++MC02_HipControl.tx_errors; stop(MC02_HIP_STOP_CAN,1); return; }
    if(!status) return; /* Never accumulate old control frames. */
    if(MC02_HipControl.state==MC02_HIP_PREPARING) {
        for(unsigned i=0;i<4;++i) enabled_count[i]=feedback.hip_feedback_count[i];
        enabled_at=now; MC02_HipControl.state=MC02_HIP_ENABLING;
        if(!send_batch(1,0,now)) stop(MC02_HIP_STOP_CAN,1);
        return;
    }
    if(MC02_HipControl.state==MC02_HIP_ENABLING) {
        for(unsigned i=0;i<4;++i) if(feedback.hip_state[i]!=1 ||
            feedback.hip_feedback_count[i]==enabled_count[i]) all_enabled=0;
        if(!all_enabled) {
            if((uint32_t)(now-enabled_at)>200U) stop(MC02_HIP_STOP_FEEDBACK,1);
            return;
        }
        if(!HipStancePD_Start(&pd,feedback.hip_position_rad)) { stop(MC02_HIP_STOP_INPUT,1); return; }
        /* A new ramp starts from the current pose. Only its own first/update
         * result may mark it reached; never reuse a prior run's wheel gate. */
        MC02_HipControl.target_reached=0;
        MC02_HipControl.state=MC02_HIP_RUNNING; MC02_HipControl.last_control_ms=now;
        ++MC02_HipControl.starts; (void)MC02_RemoteCore_SetHipControl(1,1);
        return;
    }
    dt_ms=(uint32_t)(now-MC02_HipControl.last_control_ms);
    if(!dt_ms) return;
    if(dt_ms>20U) { stop(MC02_HIP_STOP_TIMING,1); return; }
    for(unsigned i=0;i<4;++i) if(feedback.hip_state[i]!=1) { stop(MC02_HIP_STOP_FEEDBACK,1); return; }
    if(use_rl && MC02_HipControl.stance_ready && MC02_Link.profile==8) {
        /* Direct model/output torque. No PD, target ramp, or gravity term in RUN.
         * Limits are gates: invalid state stops all outputs, never falls back to PD. */
        for(unsigned i=0;i<4;++i) {
            float q=feedback.hip_position_rad[i],v=feedback.hip_velocity_rad_s[i];
            float t=command.hip_torque_nm[i];
            if(!(q>=-MC02_HIP_TORQUE_POSITION_LIMIT_RAD && q<=MC02_HIP_TORQUE_POSITION_LIMIT_RAD &&
                 v>=-MC02_HIP_TORQUE_SPEED_LIMIT_RAD_S && v<=MC02_HIP_TORQUE_SPEED_LIMIT_RAD_S &&
                 t>=-MC02_HIP_TORQUE_LIMIT_NM && t<=MC02_HIP_TORQUE_LIMIT_NM)) {
                stop(MC02_HIP_STOP_INPUT,1); return;
            }
            output.model_torque_nm[i]=t;
            output.motor_torque_command[i]=t*config.model_to_motor_sign[i]*config.command_per_output_nm[i];
        }
        if(!send_batch(0,output.motor_torque_command,now)) { stop(MC02_HIP_STOP_CAN,1); return; }
        memcpy((void *)MC02_HipControl.model_torque_nm,output.model_torque_nm,sizeof(output.model_torque_nm));
        memcpy((void *)MC02_HipControl.motor_torque_command,output.motor_torque_command,sizeof(output.motor_torque_command));
        memcpy((void *)MC02_HipControl.requested_torque_nm,command.hip_torque_nm,sizeof(command.hip_torque_nm));
        MC02_HipControl.last_control_ms=now; ++MC02_HipControl.cycles;
        MC02_HipControl.saturated_mask=0; MC02_HipControl.rl_active=MC02_HipControl.torque_active=1;
        MC02_HipControl.command_sequence=command.sequence; active_session=command.session;
        batch_expires_us=command.expires_us;
        return;
    }
    if(use_rl && MC02_HipControl.stance_ready) {
        for(unsigned i=0;i<4;++i) {
            desired[i]=command.hip_target_rad[i];
            if(!(desired[i]>=-MC02_HIP_RL_TARGET_LIMIT_RAD && desired[i]<=MC02_HIP_RL_TARGET_LIMIT_RAD)) {
                stop(MC02_HIP_STOP_INPUT,1); return;
            }
        }
        config.target_rate_rad_s=MC02_HIP_RL_TARGET_RATE_RAD_S;
    } else {
        use_rl=0; config.target_rate_rad_s=MC02_HIP_TARGET_RATE_RAD_S;
    }
    if(!HipStancePD_UpdateTarget(&pd,&config,feedback.hip_position_rad,feedback.hip_velocity_rad_s,
                                desired,(float)dt_ms*.001f,&output)) { stop(MC02_HIP_STOP_INPUT,1); return; }
    if(!send_batch(0,output.motor_torque_command,now)) { stop(MC02_HIP_STOP_CAN,1); return; }
    MC02_HipControl.last_control_ms=now; ++MC02_HipControl.cycles;
    memcpy((void *)MC02_HipControl.target_rad,output.target_rad,sizeof(output.target_rad));
    memcpy((void *)MC02_HipControl.model_torque_nm,output.model_torque_nm,sizeof(output.model_torque_nm));
    memcpy((void *)MC02_HipControl.motor_torque_command,output.motor_torque_command,sizeof(output.motor_torque_command));
    MC02_HipControl.saturated_mask=output.saturated_mask; MC02_HipControl.target_reached=output.target_reached;
    if(!use_rl && output.target_reached) MC02_HipControl.stance_ready=1;
    MC02_HipControl.rl_active=(uint8_t)use_rl;
    MC02_HipControl.torque_active=0;
    if(use_rl) {
        MC02_HipControl.command_sequence=command.sequence; active_session=command.session;
        batch_expires_us=command.expires_us;
    }
    memcpy((void *)MC02_HipControl.requested_rad,desired,sizeof(desired));
    }
}
void MC02_HipControl_Poll(uint32_t now)
{
    /* Validation, target update and CAN submission share command publication's
     * lock. A UART invalidation cannot interleave with an actuator submission. */
    taskENTER_CRITICAL(); poll(now); taskEXIT_CRITICAL();
}
