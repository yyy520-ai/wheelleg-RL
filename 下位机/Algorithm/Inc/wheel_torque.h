#ifndef WHEEL_TORQUE_H
#define WHEEL_TORQUE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* User-supplied M3508 gearbox OUTPUT-shaft coefficient, 2026-11-01.
 * C620 command code is not amperes. Do not apply the gearbox ratio again. */
#define MC02_M3508_CURRENT_TO_TORQUE_NM 0.00030029296875f
#define MC02_M3508_TORQUE_TO_CURRENT 3330.081300813008f
#define MC02_C620_CURRENT_MAX 16384
#define MC02_WHEEL_TORQUE_LIMIT_NM 2.8f
#define MC02_WHEEL_COMMAND_ID 0x200U
enum { MC02_WHEEL_RIGHT=0, MC02_WHEEL_LEFT=1 };
typedef struct {
    uint8_t data[8];
    int16_t current_code;
    float motor_output_nm; /* Quantized command, NOT measured torque. */
    uint8_t limited;
} MC02_WheelTorqueFrame;
/* Nm uses each motor's positive C620-current direction, NOT model joint signs.
 * M3508 positive current/torque is COUNTERCLOCKWISE viewed from output toward
 * motor; DM3519 positive torque is CLOCKWISE. Do not reuse the hip convention.
 * Right: CAN2 slot 1. Left: CAN1 slot 2. All unused slots are zero.
 * Returns 0 for bad index / nonfinite input / null out (out is zero if present).
 * Finite torque is clamped to the policy limit, then quantized toward zero. */
int MC02_WheelTorque_Build(uint8_t wheel,float motor_output_nm,MC02_WheelTorqueFrame *out);
/* Command-code inverse conversion only; not a claim about feedback-current units. */
float MC02_WheelTorque_FromCommand(int16_t current_code);
#ifdef __cplusplus
}
#endif
#endif
