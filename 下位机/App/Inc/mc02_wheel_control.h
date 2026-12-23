#ifndef MC02_WHEEL_CONTROL_H
#define MC02_WHEEL_CONTROL_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define MC02_WHEEL_CONTROL_PERIOD_MS 5U
#define MC02_WHEEL_CAN_TIMEOUT_MS 10U
enum { MC02_WHEEL_IDLE=0, MC02_WHEEL_WAIT_RUN=1, MC02_WHEEL_RUNNING=2,
       MC02_WHEEL_STOPPED=3 };
enum { MC02_WHEEL_STOP_NONE=0, MC02_WHEEL_STOP_COMMAND=1, MC02_WHEEL_STOP_EXPIRED=2,
       MC02_WHEEL_STOP_LINK=3, MC02_WHEEL_STOP_REMOTE=4, MC02_WHEEL_STOP_FEEDBACK=5,
       MC02_WHEEL_STOP_EPOCH=6, MC02_WHEEL_STOP_HIP=7, MC02_WHEEL_STOP_CAN=8,
       MC02_WHEEL_STOP_TIMING=9, MC02_WHEEL_STOP_CONFIG=10, MC02_WHEEL_STOP_REQUEST=11 };
enum { MC02_WHEEL_CAN_FAULT_NONE=0, MC02_WHEEL_CAN_FAULT_SUBMIT=1,
       MC02_WHEEL_CAN_FAULT_NO_ACK=2, MC02_WHEEL_CAN_FAULT_TIMEOUT=3,
       MC02_WHEEL_CAN_FAULT_REQUEST=4 };
typedef struct {
    uint32_t cycles,starts,stops,tx_errors,confirmed_batches;
    uint32_t zero_batches,expiry_zero_count,last_control_ms,command_sequence; /* zero_batches counts attempts */
    uint32_t mode_epoch,zero_epoch,execution_age_us,remaining_us;
    uint64_t expires_us;
    float requested_model_nm[2],submitted_motor_nm[2];
    int16_t submitted_current[2];
    uint8_t state,stop_reason,gate_reason,owned,config_valid;
    /* Last CAN failure, captured before cancellation/zero overwrites registers.
     * Debugger-only diagnostics; success/STOP/reentry do not clear this evidence. */
    uint8_t can_fault_stage,can_fault_wheel,can_fault_request_status;
    uint32_t can_fault_ms,can_fault_mask,can_fault_txbrp,can_fault_txbto;
    uint32_t can_fault_txbcf,can_fault_psr,can_fault_ecr,can_fault_hal_error;
} MC02_WheelControlState;
extern volatile MC02_WheelControlState MC02_WheelControl;
/* Chassis owner only, AFTER remote/feedback/hip PD. RUN requires fast profile 5
 * and a completed local stance target ramp (not measured position convergence).
 * TEST_ONLY never grants wheel output ownership.
 * RUNNING means paired CAN submissions; confirmed_batches is bus transmission
 * completion, neither is a motor torque measurement. */
void MC02_WheelControl_Init(void);
void MC02_WheelControl_Poll(uint32_t now_ms);
#ifdef __cplusplus
}
#endif
#endif
