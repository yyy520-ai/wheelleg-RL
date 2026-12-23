#include "mc02_remote.h"
#include "mc02_control_config.h"
#include <string.h>

volatile MC02_RemoteState MC02_Remote;
static uint8_t candidate, pending, index_in_batch, stop_index;
static uint32_t candidate_since, tx_since, settle_since, last_stop;

static void notify(uint32_t events,uint8_t reason)
{
    if(++MC02_Remote.event_id==0) ++MC02_Remote.event_id;
    MC02_Remote.pending_events|=events; MC02_Remote.last_reason=reason;
}
void MC02_RemoteCore_RequestStatusAck(void)
{
    if(!MC02_Remote.pending_events)
        notify(MC02_EVENT_ANGLE_STATUS,MC02_REASON_ANGLE_STATUS);
}
static void set_mode(uint8_t mode,uint8_t reason)
{
    uint32_t events=MC02_EVENT_MODE_CHANGED;
    if(mode==MC02_Remote.mode) return;
    if(MC02_Remote.mode==MC02_MODE_RL) events|=MC02_EVENT_RL_EXIT;
    if(mode==MC02_MODE_RL) events|=MC02_EVENT_RL_ENTER;
    if(++MC02_Remote.mode_epoch==0) ++MC02_Remote.mode_epoch;
    MC02_Remote.mode=mode; notify(events,reason);
    if(mode!=MC02_MODE_RL) {
        MC02_Remote.hip_control_owned=MC02_Remote.hip_output_enabled=0;
        MC02_Remote.wheel_output_enabled=MC02_Remote.output_enabled=0;
        MC02_Remote.wheel_control_owned=0;
    }
}

static void cancel_zero(void)
{
    MC02_RemoteIO_Cancel(); pending=0;
    if (MC02_Remote.zero_state>=MC02_ZERO_DISABLING &&
        MC02_Remote.zero_state<=MC02_ZERO_WRITING)
    {
        MC02_Remote.zero_state=MC02_ZERO_ABORTED;
        MC02_Remote_OnZeroAbort(); notify(MC02_EVENT_ZERO_ABORTED,MC02_REASON_SWITCH);
    }
}
static void safe_off(uint8_t reason)
{
    cancel_zero(); set_mode(MC02_MODE_OFF,reason);
    MC02_Remote.rl_requested=0; MC02_Remote.output_enabled=0;
    MC02_Remote.hip_control_owned=MC02_Remote.hip_output_enabled=MC02_Remote.wheel_output_enabled=0;
    MC02_Remote.wheel_control_owned=0;
    MC02_Remote.armed=0; candidate=255;
}
void MC02_RemoteCore_Init(void)
{
    memset((void *)&MC02_Remote,0,sizeof(MC02_Remote));
    candidate=255; pending=0; index_in_batch=stop_index=0;
    candidate_since=tx_since=settle_since=last_stop=0;
    notify(MC02_EVENT_BOOT,MC02_REASON_BOOT);
}
int MC02_RemoteCore_SetHipControl(uint8_t owned,uint8_t enabled)
{
    uint8_t old=MC02_Remote.output_enabled;
    if(MC02_COMM_TEST_ONLY && owned) return 0;
    if(owned && !(MC02_Remote.online && MC02_Remote.mode==MC02_MODE_RL && MC02_Remote.rl_requested)) return 0;
    if(owned && !MC02_Remote.hip_control_owned) { MC02_RemoteIO_Cancel(); pending=0; }
    MC02_Remote.hip_control_owned=owned?1:0;
    MC02_Remote.hip_output_enabled=(owned && enabled)?1:0;
    MC02_Remote.output_enabled=(MC02_Remote.hip_output_enabled || MC02_Remote.wheel_output_enabled)?1:0;
    if(old!=MC02_Remote.output_enabled) notify(MC02_EVENT_MODE_CHANGED,MC02_REASON_SWITCH);
    return 1;
}
int MC02_RemoteCore_SetWheelControl(uint8_t owned,uint8_t enabled)
{
    uint8_t old=MC02_Remote.wheel_output_enabled;
    if(MC02_COMM_TEST_ONLY && owned) return 0;
    if(owned && !(MC02_Remote.online && MC02_Remote.mode==MC02_MODE_RL && MC02_Remote.rl_requested)) return 0;
    if(owned && !MC02_Remote.wheel_control_owned) { MC02_RemoteIO_Cancel(); pending=0; }
    MC02_Remote.wheel_control_owned=owned?1:0;
    MC02_Remote.wheel_output_enabled=(owned && enabled)?1:0;
    MC02_Remote.output_enabled=(MC02_Remote.hip_output_enabled || MC02_Remote.wheel_output_enabled)?1:0;
    if(old!=MC02_Remote.wheel_output_enabled) notify(MC02_EVENT_MODE_CHANGED,MC02_REASON_SWITCH);
    return 1;
}
void MC02_RemoteCore_StopRun(uint8_t reason) { safe_off(reason); }
void MC02_RemoteCore_Invalid(void)
{
    ++MC02_Remote.invalid_frames; MC02_Remote.online=0; safe_off(MC02_REASON_RC_INVALID);
    notify(MC02_EVENT_RC_INVALID,MC02_REASON_RC_INVALID);
}
void MC02_RemoteCore_Input(uint8_t left,uint8_t right,const int16_t *ch,uint32_t stamp)
{
    uint8_t requested=255; int i;
    if (!ch || left<1 || left>3 || right<1 || right>3) {
        MC02_RemoteCore_Invalid(); return;
    }
    for(i=0;i<5;++i) if(ch[i]<-700 || ch[i]>700) {
        MC02_RemoteCore_Invalid(); return;
    }
    if(MC02_Remote.online && (uint32_t)(stamp-MC02_Remote.last_rx_ms)>MC02_RC_TIMEOUT_MS) {
        safe_off(MC02_REASON_RC_LOST); notify(MC02_EVENT_RC_LOST,MC02_REASON_RC_LOST);
    } else if(!MC02_Remote.online) safe_off(MC02_REASON_RC_LOST);
    MC02_Remote.last_rx_ms=stamp; MC02_Remote.online=1; ++MC02_Remote.frames;
    MC02_Remote.left=left; MC02_Remote.right=right;
    for(i=0;i<5;++i) MC02_Remote.channels[i]=ch[i];
    /* Existing DBUS convention: DOWN=2, MID=3, UP=1. */
    if(left==2 && right==2) requested=MC02_MODE_OFF;
    if(left==3 && right==2) requested=MC02_MODE_ZERO;
    if(left==2 && right==3) requested=MC02_MODE_RL;
    /* Pure link tests never write encoder zero points. */
    if(MC02_COMM_TEST_ONLY && requested==MC02_MODE_ZERO) requested=MC02_MODE_OFF;
    if(requested==255) { safe_off(MC02_REASON_UNDEFINED_SWITCH); return; }
    if(candidate!=requested) { candidate=requested; candidate_since=stamp; }
    /* Leave active modes immediately; only entering a mode is debounced. */
    if(MC02_Remote.mode!=requested) {
        cancel_zero(); set_mode(MC02_MODE_OFF,MC02_REASON_SWITCH); MC02_Remote.rl_requested=0;
    }
    if((uint32_t)(stamp-candidate_since)<MC02_RC_DEBOUNCE_MS) return;
    if(requested==MC02_MODE_OFF) {
        MC02_Remote.armed=1; return;
    }
    if(!MC02_Remote.armed || MC02_Remote.mode==requested) return;
    /* Consume the interlock: another ZERO/RL entry needs stable DOWN/DOWN. */
    MC02_Remote.armed=0; set_mode(requested,MC02_REASON_SWITCH);
    if(requested==MC02_MODE_ZERO) {
        MC02_RemoteIO_Cancel(); pending=0; index_in_batch=0;
        MC02_Remote.disable_sent_mask=MC02_Remote.zero_sent_mask=0;
        MC02_Remote.zero_state=MC02_ZERO_DISABLING; ++MC02_Remote.zero_requests;
        MC02_Remote_OnZeroBegin(); notify(MC02_EVENT_ZERO_BEGIN,MC02_REASON_SWITCH);
    } else MC02_Remote.rl_requested=1;
}
static void zero_failed(void)
{
    MC02_RemoteIO_Cancel(); pending=0; ++MC02_Remote.tx_errors;
    MC02_Remote.zero_state=MC02_ZERO_FAILED;
    MC02_Remote_OnZeroAbort(); notify(MC02_EVENT_ZERO_FAILED,MC02_REASON_CAN_ERROR);
}
void MC02_RemoteCore_Step(uint32_t now)
{
    int status; uint8_t phase,skipped;
    if(MC02_COMM_TEST_ONLY) {
        if(MC02_Remote.mode==MC02_MODE_ZERO) safe_off(MC02_REASON_SWITCH);
        MC02_Remote.hip_control_owned=MC02_Remote.wheel_control_owned=0;
        MC02_Remote.hip_output_enabled=MC02_Remote.wheel_output_enabled=MC02_Remote.output_enabled=0;
    }
    if(MC02_Remote.online && (uint32_t)(now-MC02_Remote.last_rx_ms)>MC02_RC_TIMEOUT_MS) {
        MC02_Remote.online=0; safe_off(MC02_REASON_RC_LOST);
        notify(MC02_EVENT_RC_LOST,MC02_REASON_RC_LOST);
    }
    /* Dedicated owners control active outputs; this core services idle/stop
     * traffic only. No wheel command is authorized by an RC switch alone. */
    if(!MC02_Remote.wheel_control_owned) MC02_Remote.wheel_output_enabled=0;
    MC02_Remote.output_enabled=(MC02_Remote.hip_output_enabled || MC02_Remote.wheel_output_enabled)?1:0;
    phase=MC02_Remote.zero_state;
    if(MC02_Remote.mode==MC02_MODE_ZERO && phase>=MC02_ZERO_DISABLING && phase<=MC02_ZERO_WRITING) {
        if(phase==MC02_ZERO_SETTLING) {
            if((uint32_t)(now-settle_since)<MC02_ZERO_SETTLE_MS) return;
            MC02_Remote.zero_state=MC02_ZERO_WRITING; index_in_batch=0;
            phase=MC02_ZERO_WRITING;
        }
        if(pending) {
            status=MC02_RemoteIO_Status();
            if(status<0 || (uint32_t)(now-tx_since)>MC02_CAN_TX_TIMEOUT_MS) { zero_failed(); return; }
            if(!status) return;
            pending=0;
            if(phase==MC02_ZERO_DISABLING && index_in_batch<4) MC02_Remote.disable_sent_mask|=(uint8_t)(1U<<index_in_batch);
            else if(phase==MC02_ZERO_WRITING) {
                MC02_Remote.zero_sent_mask|=(uint8_t)(1U<<index_in_batch);
                MC02_Remote_OnZeroTransmitted(index_in_batch);
            }
            if(++index_in_batch==(phase==MC02_ZERO_DISABLING ? 6 : 4)) {
                if(phase==MC02_ZERO_DISABLING) {
                    MC02_Remote.zero_state=MC02_ZERO_SETTLING; settle_since=now;
                } else {
                    MC02_Remote.zero_state=MC02_ZERO_SENT;
                    notify(MC02_EVENT_ZERO_SENT,MC02_REASON_SWITCH);
                }
                return;
            }
        }
        /* All four disable transmissions must succeed BEFORE the first FE. */
        if(!MC02_RemoteIO_Send(index_in_batch,phase==MC02_ZERO_DISABLING ? 0xfd : 0xfe)) {
            zero_failed(); return;
        }
        pending=1; tx_since=now; return;
    }
    /* Periodic disable and zero C620 current, including boot/lost/RL-waiting. */
    if(pending) {
        status=MC02_RemoteIO_Status();
        if(!status && (uint32_t)(now-tx_since)<=MC02_CAN_TX_TIMEOUT_MS) return;
        if(status!=1) { ++MC02_Remote.tx_errors; MC02_RemoteIO_Cancel(); }
        pending=0;
    }
    if((uint32_t)(now-last_stop)<5U) return;
    last_stop=now;
    for(skipped=0;skipped<6;++skipped) {
        if((stop_index<4 && !MC02_Remote.hip_control_owned) ||
           (stop_index>=4 && !MC02_Remote.wheel_control_owned)) break;
        stop_index=(uint8_t)((stop_index+1U)%6U);
    }
    if(skipped==6) return;
    if(MC02_RemoteIO_Send(stop_index,0xfd)) { pending=1; tx_since=now; }
    else ++MC02_Remote.tx_errors;
    stop_index=(uint8_t)((stop_index+1U)%6U);
}

void MC02_RemoteCore_AnglesChanged(uint8_t tracking,uint8_t referenced,uint8_t faults,uint8_t waiting)
{
    uint32_t events=MC02_EVENT_ANGLE_STATUS;
    if(tracking==MC02_Remote.joint_tracking_mask && referenced==MC02_Remote.joint_reference_mask &&
       faults==MC02_Remote.joint_fault_mask && waiting==MC02_Remote.joint_zero_wait_mask) return;
    if(referenced==15 && MC02_Remote.joint_reference_mask!=15) events|=MC02_EVENT_ZERO_REFERENCED;
    MC02_Remote.joint_tracking_mask=tracking; MC02_Remote.joint_reference_mask=referenced;
    MC02_Remote.joint_fault_mask=faults; MC02_Remote.joint_zero_wait_mask=waiting;
    notify(events,MC02_REASON_ANGLE_STATUS);
}
int MC02_RemoteCore_AckEvents(uint32_t event_id)
{
    if(!event_id || event_id!=MC02_Remote.event_id) return 0;
    MC02_Remote.pending_events=0; return 1;
}
