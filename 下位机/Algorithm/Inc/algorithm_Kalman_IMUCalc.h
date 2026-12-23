#ifndef __KALMAN_IMUCALC_H
#define __KALMAN_IMUCALC_H	 

#include "math.h"

struct Kalmam_IMU_t
{
    float angle;
    float bias;
    float rate;
    float P[2][2];

    void Kalman_Init()
    {
        angle = 0;
        bias = 0;
        P[0][0] = 1;
        P[0][1] = 0;
        P[1][0] = 0;
        P[1][1] = 1;
    }
    void Kalman_Update(float newAngle, float newRate, float dt)
    {
        rate = newRate - bias;
        angle += dt * rate;

        P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + 1);
        P[0][1] -= dt * P[1][1];
        P[1][0] -= dt * P[1][1];
        P[1][1] += dt;

        float S = P[0][0] + 1;
        float K[2];
        K[0] = P[0][0] / S;
        K[1] = P[1][0] / S;

        float y = newAngle - angle;

        angle += K[0] * y;
        bias += K[1] * y;

        float P00_temp = P[0][0];
        float P01_temp = P[0][1];

        P[0][0] -= K[0] * P00_temp;
        P[0][1] -= K[0] * P01_temp;
        P[1][0] -= K[1] * P00_temp;
        P[1][1] -= K[1] * P01_temp;
    }
};


class Kalman_IMU_c
{
public:
    void Angle_Calc(float gx, float gy, float gz, float ax, float ay, float az);
    void Kalman_Init();

//		icm42688RawData_t accData;
//		icm42688RawData_t GyroData;

    Kalmam_IMU_t kalman_IMU_Yaw;
    Kalmam_IMU_t kalman_IMU_Pitch;
    Kalmam_IMU_t kalman_IMU_Roll;
};

#endif
