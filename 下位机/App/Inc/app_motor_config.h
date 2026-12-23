#ifndef APP_MOTOR_CONFIG_H
#define APP_MOTOR_CONFIG_H

#include "app_motor.h"

/* hip1 right rear, hip2 right front, hip3 left front, hip4 left rear. */
extern DM_Motor_CAN_Ctrl MC02_Hips[4];
/* [0] right/CAN2/C620#1, [1] left/CAN1/C620#2. Receive-local index is 0. */
extern Motor_CAN_Ctrl MC02_Wheels[2];
extern const motor_measure_t *MC02_WheelFeedback[2];
extern const DM_Motor_measure_t *MC02_HipFeedback[4];

#endif /* APP_MOTOR_CONFIG_H */
