#ifndef MC02_FEEDBACK_H
#define MC02_FEEDBACK_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    uint32_t sample_time_ms,sequence,zero_epoch;
    float quaternion_wxyz[4]; /* body -> world */
    float rpy_rad[3],gyro_body_rad_s[3],accel_body_m_s2[3],gravity_body[3];
    float hip_output_rad[4],hip_output_rad_s[4]; /* confirmed rotor unwrap /19.20321 */
    float hip_position_rad[4],hip_velocity_rad_s[4]; /* model units, check model mask */
    float wheel_output_rad_s[2],wheel_velocity_rad_s[2]; /* motor then model signs */
    float previous_wheel_motor_torque_nm[2],previous_wheel_torque_nm[2];
    uint32_t imu_age_ms,hip_age_ms[4],wheel_age_ms[2],wheel_command_age_ms[2];
    uint32_t hip_feedback_count[4],wheel_feedback_count[2];
    float imu_temperature_c,hip_temperature_mos_c[4],hip_temperature_rotor_c[4];
    float hip_raw_velocity[4],hip_raw_torque[4]; /* protocol values, not converted */
    int16_t wheel_rotor_rpm[2],wheel_raw_current[2];
    uint8_t wheel_temperature_c[2],hip_state[4],hip_angle_fault[4];
    uint8_t imu_state,imu_error,imu_valid;
    uint8_t hip_position_valid_mask,hip_velocity_valid_mask,hip_model_valid_mask;
    uint8_t hip_position_scale_confirmed; /* continuity/reference validity does not establish units */
    uint8_t wheel_valid_mask,wheel_model_valid_mask,previous_torque_valid_mask;
    uint8_t previous_motor_torque_valid_mask,dm_fault_mask;
    uint8_t tracking_mask,reference_mask,zero_wait_mask,joint_fault_mask;
    uint8_t valid; /* All model observation fields valid, including command history. */
} MC02_FeedbackState;
extern volatile MC02_FeedbackState MC02_Feedback;
/* Single periodic owner (chassis task). Source ages describe this snapshot;
 * sources are copied atomically but are not physically sampled simultaneously.
 * Four hip velocities use differences of continuous output angle, not DM VEl. */
void MC02_Feedback_Init(void);
void MC02_Feedback_Poll(uint32_t now_ms);
/* Atomic copy. Returns the published aggregate valid flag. Consumers must also
 * account for time elapsed since sample_time_ms. Invalid numeric fields are zero
 * or diagnostic values: use masks, never assume a zero means a valid reading. */
int MC02_Feedback_GetSnapshot(MC02_FeedbackState *out);
#ifdef __cplusplus
}
#endif
#endif
