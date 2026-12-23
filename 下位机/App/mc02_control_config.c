#include "mc02_control_config.h"
/* Model convention dm_cw_m3508_ccw_v2: local DM axes are -Z and the
 * mirrored body transforms already encode left/right mounting. Hardware
 * positive rotor angle and output torque map directly to model positive. */
const int8_t MC02_HipModelSign[4]={1,1,1,1};
/* M3508 +current is CCW from output toward motor, unlike DM3519 +torque (CW).
 * The model wheel axes remain +Z. Both wheels' positive-current rotation
 * was also confirmed to produce positive raw CAN rpm on 2026-11-01. */
const int8_t MC02_WheelModelSign[2]={1,1};
const float MC02_HipQRefRad[4]={-1.401378575435f,0.923092709642f,-0.923092709642f,1.401378575435f};
/* Confirmed 2026-11-01: encoder reports rotor angle; MIT torque is gearbox
 * output-shaft Nm. Positive torque is clockwise viewed from output toward motor.
 * Position retains /19.20321 in motor_angle.c; torque needs no gear conversion. */
const float MC02_HipOutputNmToMit=1.0f;
const uint8_t MC02_HipPositionScaleConfirmed=1;
