#ifndef MC02_CONTROL_CONFIG_H
#define MC02_CONTROL_CONFIG_H
#include <stdint.h>
/* Ground operation is the default and the Keil target also explicitly selects
 * 0. Define 1 only for the isolated communication-test variant. Runtime UART
 * and RC requests cannot change the selected build; normal control gates apply. */
#ifndef MC02_COMM_TEST_ONLY
#define MC02_COMM_TEST_ONLY 0
#endif
#if MC02_COMM_TEST_ONLY != 0 && MC02_COMM_TEST_ONLY != 1
#error MC02_COMM_TEST_ONLY_must_be_zero_or_one
#endif
#ifdef __cplusplus
extern "C" {
#endif
/* Output-shaft physical feedback/torque -> dm_cw_m3508_ccw_v2 model.
 * Wheel rpm and current share the confirmed physical positive direction.
 * 0 remains reserved for an uncalibrated mapping. */
extern const int8_t MC02_HipModelSign[4];
extern const int8_t MC02_WheelModelSign[2];
extern const float MC02_HipQRefRad[4];
/* Confirmed rotor angle -> output angle: unwrap first, then divide by 19.20321. */
extern const uint8_t MC02_HipPositionScaleConfirmed;
/* MIT T_ff is gearbox output Nm: factor 1.0 (no additional gear conversion). */
extern const float MC02_HipOutputNmToMit;
#define MC02_M3508_REDUCTION (3591.0f/187.0f)
#define MC02_FEEDBACK_MAX_AGE_MS 50U
#define MC02_HIP_PD_KP 50.0f
#define MC02_HIP_PD_KD 0.8f
#define MC02_HIP_TORQUE_LIMIT_NM 3.5f
/* Entry-to-stance target slew, not a motor speed limit or policy update rate.
 * 1.0 rad/s was verified in the 2026-11-02 suspended stance trials. */
#define MC02_HIP_TARGET_RATE_RAD_S 1.0f
/* Profile 7 contract; mirror these values in policy_spec_v5_legs.json. */
#define MC02_HIP_RL_TARGET_LIMIT_RAD 0.5f
#define MC02_HIP_RL_TARGET_RATE_RAD_S 1.0f
/* Profile 8 direct torque gates, mirrored by policy_spec_v6_torque.json. */
#define MC02_HIP_TORQUE_POSITION_LIMIT_RAD 0.5f
#define MC02_HIP_TORQUE_SPEED_LIMIT_RAD_S 10.0f
#ifdef __cplusplus
}
#endif
#endif
