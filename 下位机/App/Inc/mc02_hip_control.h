#ifndef MC02_HIP_CONTROL_H
#define MC02_HIP_CONTROL_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
enum { MC02_HIP_IDLE=0,MC02_HIP_WAIT_CONFIG=1,MC02_HIP_WAIT_FEEDBACK=2,
       MC02_HIP_PREPARING=3,MC02_HIP_ENABLING=4,MC02_HIP_RUNNING=5,MC02_HIP_STOPPED=6 };
enum { MC02_HIP_STOP_NONE=0,MC02_HIP_STOP_REMOTE=1,MC02_HIP_STOP_FEEDBACK=2,
       MC02_HIP_STOP_CAN=3,MC02_HIP_STOP_TIMING=4,MC02_HIP_STOP_INPUT=5,
       MC02_HIP_STOP_COMMAND=6 };
typedef struct {
    uint32_t cycles,tx_errors,starts,stops,last_control_ms;
    uint32_t mode_epoch,zero_epoch;
    float target_rad[4],model_torque_nm[4],motor_torque_command[4];
    uint8_t state,stop_reason,config_valid,saturated_mask,target_reached;
    uint8_t stance_ready,rl_active;
    uint32_t command_sequence;
    float requested_rad[4];
    float requested_torque_nm[4];
    uint8_t torque_active;
} MC02_HipControlState;
extern volatile MC02_HipControlState MC02_HipControl;
/* Chassis task only. RC stance, then optional profile-7/9 position targets or profile-8 direct torque leases. */
void MC02_HipControl_Init(void);
void MC02_HipControl_Poll(uint32_t now_ms);
#ifdef __cplusplus
}
#endif
#endif
