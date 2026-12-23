#ifndef MC02_IMU_H
#define MC02_IMU_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
enum { MC02_IMU_BOOT=0, MC02_IMU_CALIBRATING=1, MC02_IMU_READY=2, MC02_IMU_FAULT=3 };
enum { MC02_IMU_ERROR_NONE=0, MC02_IMU_ERROR_INIT=1, MC02_IMU_ERROR_SAMPLE=2,
       MC02_IMU_ERROR_STALE=3, MC02_IMU_ERROR_DT=4, MC02_IMU_ERROR_FUSION=5 };
typedef struct {
    float quaternion_wxyz[4]; /* body -> world; startup heading is zero */
    float gyro_rad_s[3];      /* body X forward/Y left/Z up, bias corrected */
    float accel_m_s2[3];      /* body axes, specific force */
    float gyro_bias_rad_s[3]; /* startup bias in body axes, already subtracted */
    float rpy_rad[3];         /* body roll (right tilt +), pitch (nose down +), yaw (left +) */
    float temperature_c, dt_s;
    uint32_t sample_time_ms, sequence, sensor_time;
    uint32_t calibration_samples, error_count, missed_samples;
    uint8_t state, valid, error, init_error;
} MC02_IMU_State;
/* Watch-only diagnostic mirror. Application consumers must use GetSnapshot
 * to obtain an atomic copy with freshness checked. Call from task context. */
extern volatile MC02_IMU_State MC02_IMU;
int MC02_IMU_GetSnapshot(MC02_IMU_State *out);
void MC02_IMU_Task(void *argument);
#ifdef __cplusplus
}
#endif
#endif
