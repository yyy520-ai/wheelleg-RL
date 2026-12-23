#ifndef IMU_ATTITUDE_H
#define IMU_ATTITUDE_H
#ifdef __cplusplus
extern "C" {
#endif
/* Quaternion [w,x,y,z], input vector frame -> world; world +Z points upward.
 * Use one common right-handed frame for gyro and accel. MC02 rotates sensor
 * measurements into the body frame before calling these functions.
 * Acceleration is specific force (stationary +Z up reads +g), m/s^2.
 * Gyroscope input must be bias-corrected, rad/s. No magnetometer/yaw reference. */
int IMU_AttitudeInit(float q[4], const float accel[3]);
int IMU_AttitudeUpdate(float q[4], const float gyro[3], const float accel[3], float dt);
void IMU_AttitudeEuler(const float q[4], float rpy[3]);
#ifdef __cplusplus
}
#endif
#endif
