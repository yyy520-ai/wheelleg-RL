#include "algorithm_Kalman_IMUCalc.h"
#include "math.h"

#ifdef __cplusplus    
extern "C" {
#endif

#include "main.h"

#ifdef __cplusplus
}
#endif
//卡尔曼解算法库

#define PI 3.1415926

void Kalman_IMU_c::Angle_Calc(float gx, float gy, float gz, float ax, float ay, float az)
{
	float accel_x = ax;
	float accel_y = ay;
	float accel_z = az;
	float dt = 0.001;
	//计算加速度计算的倾斜角度
	float accel_angle_x = atan2(accel_y, sqrt(accel_x * accel_x + accel_z * accel_z)) * 180 / PI;
	float accel_angle_y = atan2(accel_x, sqrt(accel_y * accel_y + accel_z * accel_z)) * 180 / PI;
	float accel_angle_z = atan2(accel_y, accel_x) * 180 / PI;

	//一阶互补滤波
	float Angle_X_Final = 0.98 * (accel_angle_x + gx * dt) + 0.02 * accel_angle_x;
	float Angle_Y_Final = 0.98 * (accel_angle_y + gy * dt) + 0.02 * accel_angle_y;
	float Angle_Z_Final = 0.98 * (accel_angle_z + gz * dt) + 0.02 * accel_angle_z;

	kalman_IMU_Yaw.Kalman_Update(Angle_X_Final, gx, dt);
	kalman_IMU_Pitch.Kalman_Update(Angle_Y_Final, gy, dt);
	kalman_IMU_Roll.Kalman_Update(Angle_Z_Final, gz, dt);
}

// 初始化卡尔曼滤波器
void Kalman_IMU_c::Kalman_Init()
{
	kalman_IMU_Yaw.Kalman_Init();
	kalman_IMU_Pitch.Kalman_Init();
	kalman_IMU_Roll.Kalman_Init();
}

