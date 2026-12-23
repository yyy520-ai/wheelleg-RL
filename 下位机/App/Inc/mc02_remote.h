#ifndef MC02_REMOTE_H
#define MC02_REMOTE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define MC02_RC_TIMEOUT_MS 100U
#define MC02_RC_DEBOUNCE_MS 50U
#define MC02_ZERO_SETTLE_MS 20U
#define MC02_CAN_TX_TIMEOUT_MS 100U
enum { MC02_MODE_OFF=0, MC02_MODE_ZERO=1, MC02_MODE_RL=2 };
enum { MC02_ZERO_IDLE=0, MC02_ZERO_DISABLING=1, MC02_ZERO_SETTLING=2,
       MC02_ZERO_WRITING=3, MC02_ZERO_SENT=4, MC02_ZERO_FAILED=5,
       MC02_ZERO_ABORTED=6 };
enum { MC02_EVENT_BOOT=1U<<0, MC02_EVENT_RL_ENTER=1U<<1, MC02_EVENT_RL_EXIT=1U<<2,
       MC02_EVENT_ZERO_BEGIN=1U<<3, MC02_EVENT_ZERO_SENT=1U<<4,
       MC02_EVENT_ZERO_FAILED=1U<<5, MC02_EVENT_ZERO_ABORTED=1U<<6,
       MC02_EVENT_RC_LOST=1U<<7, MC02_EVENT_RC_INVALID=1U<<8,
       MC02_EVENT_ANGLE_STATUS=1U<<9, MC02_EVENT_ZERO_REFERENCED=1U<<10,
       MC02_EVENT_MODE_CHANGED=1U<<11 };
enum { MC02_REASON_BOOT=0, MC02_REASON_SWITCH=1, MC02_REASON_RC_LOST=2,
       MC02_REASON_RC_INVALID=3, MC02_REASON_UNDEFINED_SWITCH=4,
       MC02_REASON_CAN_ERROR=5, MC02_REASON_ANGLE_STATUS=6, MC02_REASON_UPPER_STOP=7 };
typedef struct {
    uint32_t last_rx_ms, frames, invalid_frames, zero_requests, tx_errors;
    int16_t channels[5];
    uint8_t left, right, online, mode, armed;
    uint8_t zero_state, disable_sent_mask, zero_sent_mask;
    uint8_t rl_requested, output_enabled;
    uint8_t hip_control_owned, hip_output_enabled, wheel_output_enabled;
    uint32_t mode_epoch, event_id, pending_events;
    uint8_t last_reason, joint_tracking_mask, joint_reference_mask, joint_fault_mask, joint_zero_wait_mask;
    uint8_t wheel_control_owned;
} MC02_RemoteState;
extern volatile MC02_RemoteState MC02_Remote;
typedef struct { uint32_t bytes, frames, bad_lengths, uart_errors; } MC02_DbusCounters;
extern volatile MC02_DbusCounters MC02_Dbus;
/* Core: one task owns these functions; timestamp is captured at UART IDLE. */
void MC02_RemoteCore_Init(void);
void MC02_RemoteCore_Input(uint8_t left,uint8_t right,const int16_t *ch,uint32_t stamp);
void MC02_RemoteCore_Invalid(void);
void MC02_RemoteCore_Step(uint32_t now);
void MC02_RemoteCore_AnglesChanged(uint8_t tracking,uint8_t referenced,uint8_t faults,uint8_t waiting);
/* Caller serializes with the remote task; a matching ACK never enables output. */
int MC02_RemoteCore_AckEvents(uint32_t event_id);
/* Periodic angle/status notification provides ACK liveness without new wire bits. */
void MC02_RemoteCore_RequestStatusAck(void);
/* Chassis-task owner: reserve hip CAN output during PD startup/running.
 * output_enabled reports ANY actuator; wheel authorization stays separate. */
int MC02_RemoteCore_SetHipControl(uint8_t owned,uint8_t enabled);
/* Chassis-task owner reserves the two wheels while executing an authorized
 * RUN. Call under the remote critical section; ownership skips idle zero TX. */
int MC02_RemoteCore_SetWheelControl(uint8_t owned,uint8_t enabled);
void MC02_RemoteCore_StopRun(uint8_t reason);
/* Board adapter: reuse UART5 RX, sbus_to_rc and existing DM command functions. */
void MC02_Remote_Init(void);
void MC02_Remote_Poll(void);
void MC02_Dbus_ByteFromISR(uint8_t byte);
void MC02_Dbus_IdleFromISR(void);
void MC02_Dbus_ErrorFromISR(void);
/* Nonblocking CAN adapter; index 0..3 hips, 4 right wheel, 5 left wheel.
 * status: 0 pending, 1 transmitted, -1 failed. TX success is NOT motor ACK. */
int MC02_RemoteIO_Send(uint8_t index,uint8_t command);
int MC02_RemoteIO_Status(void);
void MC02_RemoteIO_Cancel(void);
void MC02_Remote_OnZeroBegin(void);
void MC02_Remote_OnZeroTransmitted(uint8_t index);
void MC02_Remote_OnZeroAbort(void);
#ifdef __cplusplus
}
#endif
#endif
