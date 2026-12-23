#ifndef MOTOR_ANGLE_H
#define MOTOR_ANGLE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define DM3519_REDUCTION 19.20321
#define DM3519_POSITION_PERIOD_RAD 25.0f
#define MOTOR_ANGLE_MAX_GAP_MS 50U
#define MOTOR_ZERO_GUARD_MS 20U
#define MOTOR_ZERO_TIMEOUT_MS 1000U
#define MOTOR_ZERO_NEAR_RAD 0.05f
#define MOTOR_ZERO_CONFIRM_SAMPLES 3U
enum { ANGLE_OK=0, ANGLE_NOT_ZEROED=1, ANGLE_STALE=2, ANGLE_AMBIGUOUS=3,
       ANGLE_BAD_RAW=4, ANGLE_ZERO_WAIT=5, ANGLE_ZERO_TIMEOUT=6, ANGLE_ZERO_ABORTED=7 };
typedef struct {
    double motor_continuous_rad;
    float raw_motor_rad, output_rad;
    int32_t wraps;
    uint32_t last_rx_ms, zero_sent_ms, feedback_count;
    uint8_t seen, tracking, referenced, zero_wait, zero_samples, fault;
} MotorAngle;
void MotorAngle_Init(MotorAngle *a);
void MotorAngle_ZeroBegin(MotorAngle *a);
void MotorAngle_ZeroTransmitted(MotorAngle *a,uint32_t now);
void MotorAngle_ZeroAbort(MotorAngle *a);
void MotorAngle_Input(MotorAngle *a,float raw,uint32_t now);
void MotorAngle_Tick(MotorAngle *a,uint32_t now);
#ifdef __cplusplus
}
#endif
#endif
