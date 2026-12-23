#ifndef MC02_WHEEL_TORQUE_H
#define MC02_WHEEL_TORQUE_H
#include "wheel_torque.h"
#ifdef __cplusplus
extern "C" {
#endif
enum { MC02_WHEEL_REQUEST_OK=0, MC02_WHEEL_REQUEST_INVALID=1, MC02_WHEEL_REQUEST_BLOCKED=2 };
typedef struct {
    uint32_t tx_buffer; /* HAL request mask, for caller's completion/abort tracking. */
    float motor_output_nm;
    int16_t current_code;
    uint8_t request_status, limited;
} MC02_WheelTorqueResult;
typedef struct {
    uint32_t submitted_frames,tx_errors,invalid_requests,blocked_requests;
    uint32_t last_submit_ms[2];
    float last_submitted_motor_nm[2];
    int16_t last_submitted_current[2];
    uint8_t submitted_mask;
} MC02_WheelTorqueCounters;
extern volatile MC02_WheelTorqueCounters MC02_WheelTorque;
/* Task-context primitive; [0] right CAN2, [1] left CAN1. Returns 1 only when
 * HAL queued this frame, NOT motor acknowledgement. out is mandatory.
 * Invalid Nm or unauthorized nonzero requests submit ZERO for the chosen wheel;
 * out->request_status distinguishes that fallback from accepting the request.
 * Nonzero needs wheel_output_enabled + live RC + RL mode; this module never
 * authorizes wheels. Hip-only stance PD must NOT enable wheel torque.
 * Caller owns periodic paired scheduling, command expiry and failure handling.
 * Model-to-motor signs must be applied upstream; input is gearbox output-shaft Nm.
 * Positive M3508 input follows positive C620 current: CCW viewed toward motor. */
int MC02_WheelTorque_Submit(uint8_t wheel,float motor_output_nm,MC02_WheelTorqueResult *out);
void MC02_WheelTorque_GetCounters(MC02_WheelTorqueCounters *out);
#ifdef __cplusplus
}
#endif
#endif
