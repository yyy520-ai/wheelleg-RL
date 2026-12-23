#ifndef MC02_COMMAND_H
#define MC02_COMMAND_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define MC02_LINK_COMMAND 0x20U
#define MC02_COMMAND_PAYLOAD_SIZE 32U
#define MC02_LINK_LEGS_COMMAND 0x22U
#define MC02_LEGS_COMMAND_PAYLOAD_SIZE 48U
#define MC02_LINK_TORQUE_COMMAND 0x23U
enum { MC02_COMMAND_STOP=0, MC02_COMMAND_TEST_ONLY=1, MC02_COMMAND_RUN=2 };
enum {
    MC02_COMMAND_REASON_NONE=0, MC02_COMMAND_REASON_LENGTH=1,
    MC02_COMMAND_REASON_MODE=2, MC02_COMMAND_REASON_TORQUE=3,
    MC02_COMMAND_REASON_TTL=4, MC02_COMMAND_REASON_REFERENCE=5,
    MC02_COMMAND_REASON_EXPIRED=6, MC02_COMMAND_REASON_EPOCH=7,
    MC02_COMMAND_REASON_REMOTE=8, MC02_COMMAND_REASON_FEEDBACK=9,
    MC02_COMMAND_REASON_STOP_PENDING=10, MC02_COMMAND_REASON_LINK_RESET=11,
    MC02_COMMAND_REASON_UART_ERROR=12, MC02_COMMAND_REASON_REPLAY=13,
    MC02_COMMAND_REASON_SESSION=14, MC02_COMMAND_REASON_REFERENCE_ORDER=15,
    MC02_COMMAND_REASON_COMM_TEST_ONLY=16, MC02_COMMAND_REASON_HIP_TARGET=17
};
typedef struct {
    uint32_t session,sequence,reference_sequence,mode_epoch,zero_epoch;
    uint32_t accepted_count,rejected_count,stopped_count,expired_count,invalidated_count;
    uint64_t reference_sample_time_us,expires_us;
    float wheel_torque_nm[2]; /* model/output Nm: accepted request, NOT applied torque */
    uint16_t valid_for_ms;
    uint8_t mode,reason,valid,stop_pending,last_reject_reason;
    /* MCU-clock diagnostics. Ages/gaps saturate at UINT32_MAX; lifetime
     * counters survive link reconnects. No extra UART bytes are generated. */
    uint32_t last_reference_age_us,last_accepted_age_us,max_accepted_age_us;
    uint32_t last_remaining_us,last_coverage_gap_us,max_coverage_gap_us;
    uint32_t coverage_gap_count,reference_order_rejections,late_rejected_count;
    float hip_target_rad[4]; /* Absolute MODEL rad; profiles 7/9 only. */
    uint8_t hip_targets_valid;
    float hip_torque_nm[4]; /* Model/output Nm, profile 8 only. */
    uint8_t hip_torque_valid;
} MC02_CommandState;
extern volatile MC02_CommandState MC02_Command;
/* Communication task owns Init/RecordState/Receive/Poll/Invalidate. A session
 * change clears pending commands/references, never an unconsumed STOP request. */
void MC02_Command_Init(uint32_t session);
/* Record only FULL_STATE successfully copied into the UART TX queue. */
void MC02_Command_RecordState(uint32_t sequence,uint64_t sample_time_us,
                             uint32_t mode_epoch,uint32_t zero_epoch,uint8_t valid);
/* Engine MUST validate CRC, current session, profile and increasing frame
 * sequence before calling. STOP ignores state reference/TTL/epochs but requires
 * two finite zero torques. RUN and TEST_ONLY are mailbox requests only.
 * Within one session/epoch pair, each accepted reference must have a newer
 * frame sequence AND a strictly newer source time. A retransmission cannot
 * renew a lease, even if it carries a larger TTL or COMMAND frame sequence. */
int MC02_Command_Receive(uint32_t sequence,const uint8_t *payload,uint16_t length,
                         uint64_t now_us,uint32_t now_ms);
int MC02_Command_ReceiveLegs(uint32_t sequence,const uint8_t *payload,uint16_t length,
                             uint64_t now_us,uint32_t now_ms);
int MC02_Command_ReceiveTorque(uint32_t sequence,const uint8_t *payload,uint16_t length,
                               uint64_t now_us,uint32_t now_ms);
void MC02_Command_Poll(uint64_t now_us,uint32_t now_ms);
void MC02_Command_Invalidate(uint8_t reason);
/* Atomic copy; consumer must recheck time/current mode before eventual output. */
int MC02_Command_GetSnapshot(MC02_CommandState *out);
/* Chassis-task owner consumes once, then calls RemoteCore_StopRun. This module
 * never writes motors or enters the remote core from the communication task. */
int MC02_Command_TakeStopRequest(void);
#ifdef __cplusplus
}
#endif
#endif
