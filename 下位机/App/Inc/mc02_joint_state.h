#ifndef MC02_JOINT_STATE_H
#define MC02_JOINT_STATE_H
#include <stdint.h>
#include "motor_angle.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    MotorAngle hip[4]; /* right rear, right front, left front, left rear */
    uint32_t zero_epoch;
    uint8_t tracking_mask, reference_mask, fault_mask, zero_wait_mask;
} MC02_JointState;
extern volatile MC02_JointState MC02_Joints;
void MC02_Joints_Init(void);
void MC02_Joints_Input(uint8_t index,float raw_motor_rad,uint32_t now);
void MC02_Joints_ZeroBegin(void);
void MC02_Joints_ZeroTransmitted(uint8_t index,uint32_t now);
void MC02_Joints_ZeroAbort(void);
void MC02_Joints_Tick(uint32_t now);
void MC02_Joints_GetSnapshot(MC02_JointState *out);
#ifdef __cplusplus
}
#endif
#endif
