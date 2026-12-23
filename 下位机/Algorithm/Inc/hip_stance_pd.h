#ifndef HIP_STANCE_PD_H
#define HIP_STANCE_PD_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define HIP_STANCE_PD_COUNT 4U
#define HIP_STANCE_PD_MAX_DT_S 0.02f
typedef struct {
    float kp, kd;                 /* Nm/rad, Nm/(rad/s), output-shaft units. */
    float torque_limit_nm;        /* Symmetric output-shaft limit. */
    float target_rate_rad_s;      /* Slew from entry pose to model q=0. */
    int8_t model_to_motor_sign[4]; /* Exactly +1/-1, also used for torque. */
    float command_per_output_nm[4]; /* Positive T_ff units per output Nm. */
} HipStancePD_Config;
typedef struct {
    float target_rad[4];          /* Model coordinates, not hardware zero. */
    uint8_t active;
} HipStancePD_State;
typedef struct {
    float target_rad[4];
    float model_torque_nm[4];     /* Limited output-shaft torque. */
    float motor_torque_command[4]; /* Sign/unit converted MIT T_ff. */
    uint8_t saturated_mask;
    uint8_t target_reached;
} HipStancePD_Output;

/* Caller owns feedback validity, enable/disable, scheduling and actual CAN I/O.
 * Start seeds the reference at the current MODEL pose. Every Update slews it
 * toward the policy's fixed [0,0,0,0] stance; it does not redefine joint zero.
 * q/dq must already use model coordinates and output-shaft rad/rad/s.
 * Invalid parameters/input clear the output, stop the state and return 0.
 * There is no default direction/unit guess; all mapping fields are required. */
int HipStancePD_Start(HipStancePD_State *state,const float model_q[4]);
void HipStancePD_Stop(HipStancePD_State *state);
int HipStancePD_Update(HipStancePD_State *state,const HipStancePD_Config *config,
                      const float model_q[4],const float model_dq[4],float dt_s,
                      HipStancePD_Output *out);
/* Same PD/limits, slew toward the supplied finite MODEL target. */
int HipStancePD_UpdateTarget(HipStancePD_State *state,const HipStancePD_Config *config,
                            const float model_q[4],const float model_dq[4],
                            const float desired_rad[4],float dt_s,HipStancePD_Output *out);
#ifdef __cplusplus
}
#endif
#endif
