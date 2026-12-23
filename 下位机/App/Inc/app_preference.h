#ifndef __APP_PREFERENCE_H
#define __APP_PREFERENCE_H

#include <stddef.h>
#include <stdint.h>

/* ARMCC5 编译警告设置。 */
#ifdef __CC_ARM
#pragma diag_suppress 177
#pragma diag_suppress 550
#pragma diag_suppress 3337
#endif

/*
 * 编译期结构选择。
 * 下面两个默认项用于选择当前参与编译的数据结构。
 * 编写 Task 层逻辑前，应按实际机器人重新选择底盘和机器人类型。
 */
#include "app_robot_selection.h"

/* 调试功能的条件编译开关。 */
#define CPXT
#define Nom_debug

/* -------------------------------------------------------------------------- */
/* 串口用途                                                                   */
/* -------------------------------------------------------------------------- */

#define VISUAL_SERIAL                         Serial1_Ctrl
#define VisualData                            SerialData1
#define VISUAL_SERIAL_BAUD                    115200

#define KEYBOARD_MOUSE_CONTROL_SERIAL         Serial10_Ctrl
#define KEYBOARD_MOUSE_CONTROL_Data           SerialData10
#define KEYBOARD_MOUSE_CONTROL_SERIAL_BAUD    921600

#define JUDGE_SERIAL                          Serial7_Ctrl
#define JudgeData                             SerialData7
#define JUDGE_SERIAL_BAUD                     115200
#define JUDGERX_BUF_NUM                       255u
#define JUDGETX_BUF_NUM                       255u

#define GYRO_SERIAL                           Serial3_Ctrl
#define GYRO_SERIAL_BAUD                      115200
#define GYRO_BUF_NUM                          50
#define GYRO_SERIAL_Data_Lenth1               25

#define DR16_SERIAL                           Serial5_Ctrl
#define DbusData                              SerialData5
#define DR16_SERIAL_Data_Lenth                18
#define DR16_SERIAL_BAUD                      100000

#define VISUAL_SERIAL_HEADER                  0xff
#define VISUAL_SERIAL_TAIL                    0xfe
#define KEYBOARD_MOUSE_CONTROL_HEADER
#define KEYBOARD_MOUSE_CONTROL_TAIL
#define CHASSIS_SERIAL_HEADER                 0xff
#define CHASSIS_SERIAL_TAIL                   0xfe

/* -------------------------------------------------------------------------- */
/* 串口接收配置                                                               */
/* -------------------------------------------------------------------------- */

/*
 * 按长度收包时，Header 和 Tail 可以设为 NULL。
 * Lenth0..3 表示允许的帧长，Buffer_Size 表示接收缓冲区大小。
 */
#define Serial_NORMAL_Mode                    0
#define Serial_DMA_Mode                       1

#define Serial1_Data_Header                   0x4D
#define Serial1_Data_Tail                     NULL
#define Serial1_Data_Lenth0                   13
#define Serial1_Data_Lenth1                   NULL
#define Serial1_Data_Lenth2                   NULL
#define Serial1_Data_Lenth3                   NULL
#define Serial1_Buffer_Size                   40
#define Serial1_ITPending                     USART_IT_RXNE_AND_IDLE
#define Serial1_Mode                          Serial_NORMAL_Mode

#define Serial3_Data_Header                   0xAA
#define Serial3_Data_Tail                     NULL
#define Serial3_Data_Lenth0                   10
#define Serial3_Data_Lenth1                   NULL
#define Serial3_Data_Lenth2                   NULL
#define Serial3_Data_Lenth3                   NULL
#define Serial3_Buffer_Size                   40
#define Serial3_ITPending                     USART_IT_RXNE_AND_IDLE
#define Serial3_Mode                          Serial_NORMAL_Mode

#define Serial4_Data_Header                   NULL
#define Serial4_Data_Tail                     NULL
#define Serial4_Data_Lenth0                   DR16_SERIAL_Data_Lenth
#define Serial4_Data_Lenth1                   NULL
#define Serial4_Data_Lenth2                   NULL
#define Serial4_Data_Lenth3                   NULL
#define Serial4_Buffer_Size                   38
#define Serial4_ITPending                     USART_IT_IDLE
#define Serial4_Mode                          Serial_DMA_Mode

#define Serial5_Data_Header                   NULL
#define Serial5_Data_Tail                     NULL
#define Serial5_Data_Lenth0                   DR16_SERIAL_Data_Lenth
#define Serial5_Data_Lenth1                   NULL
#define Serial5_Data_Lenth2                   NULL
#define Serial5_Data_Lenth3                   NULL
#define Serial5_Buffer_Size                   38
#define Serial5_ITPending                     USART_IT_IDLE
#define Serial5_Mode                          Serial_NORMAL_Mode

#define Serial7_Data_Header                   0xA5
#define Serial7_Data_Tail                     NULL
#define Serial7_Data_Lenth0                   0
#define Serial7_Data_Lenth1                   NULL
#define Serial7_Data_Lenth2                   NULL
#define Serial7_Data_Lenth3                   NULL
#define Serial7_Buffer_Size                   255u
#define Serial7_ITPending                     USART_IT_RXNE_AND_IDLE
#define Serial7_Mode                          Serial_NORMAL_Mode

#define Serial8_Data_Header                   0xAA
#define Serial8_Data_Tail                     NULL
#define Serial8_Data_Lenth0                   10
#define Serial8_Data_Lenth1                   0
#define Serial8_Data_Lenth2                   0
#define Serial8_Data_Lenth3                   0
#define Serial8_Buffer_Size                   40
#define Serial8_ITPending                     USART_IT_RXNE_AND_IDLE
#define Serial8_Mode                          Serial_NORMAL_Mode

#define Serial10_Data_Header                  0xA9
#define Serial10_Data_Tail                    NULL
#define Serial10_Data_Lenth0                  21
#define Serial10_Data_Lenth1                  NULL
#define Serial10_Data_Lenth2                  NULL
#define Serial10_Data_Lenth3                  NULL
#define Serial10_Buffer_Size                  42
#define Serial10_ITPending                    USART_IT_RXNE_AND_IDLE
#define Serial10_Mode                         Serial_NORMAL_Mode

#define FDCAN1_Buffer_Size                    70
#define FDCAN2_Buffer_Size                    70
#define FDCAN3_Buffer_Size                    70

/* -------------------------------------------------------------------------- */
/* 机器人参数                                                                 */
/* -------------------------------------------------------------------------- */

/*
 * 以下参数与具体机器人有关，模板中统一从零开始。
 * 完成机械和电气确认后再填写，未配置前不应产生控制输出。
 */

#define Gimbal_RC_CONTRAL_MODE                0
#define Chassis_RC_CONTRAL_MODE               0
#define AUTOSHOOT                             0

#define Yaw_RC_SEN                            0.0f
#define Pitch_RC_SEN                          0.0f
#define Yaw_Mouse_SEN                         0.0f
#define Pitch_Mouse_SEN                       0.0f
#define Camera_Pitch_Scroll_SEN               0

/* 发射机构与云台机械参数。 */
#define Normal_Fric_Speed                     0
#define Drop_Fric_Speed                       0
#define Fric_Low_Speed                        0
#define FRIC_CHANGE_SPEED                     0
#define Trigger_Stop_Time                     0.0f
#define Trigger_Stop_Time_Drop                0.0f

#define GIMBAL_PITCH_OFFSET_ECD               0
#define GIMBAL_PITCH_MAX_ECD                  0
#define GIMBAL_PITCH_MIN_ECD                  0
#define GIMBAL_PITCH_MAX_ANGLE                0.0f
#define GIMBAL_PITCH_MIN_ANGLE                0.0f

#define Drop_Yaw                              0.0f
#define Drop_Pitch                            0.0f
#define Drop_Camera_Pitch                     0

#define TRIGGER_MOTOR_REVERSE                 0.0f
#define TRIGGER_ONCE_SHOOT_NUM                0.0f
#define TRIGGER_ONE_S_SHOOT_NUM1              0.0f
#define TRIGGER_ONE_S_SHOOT_NUM2              0.0f
#define TRIGGER_ONE_S_SHOOT_NUM3              0.0f
#define TRIGGER_ONE_S_SHOOT_NUM4              0.0f
#define TRIGGER_ONE_S_SHOOT_NUM5              0.0f
#define TRIGGER_ONE_S_SHOOT_NUM6              0.0f
#define TRIGGER_ONE_S_SHOOT_NUM7              0.0f
#define TRIGGER_ONE_S_SHOOT_NUM8              0.0f
#define TRIGGER_ONE_S_SHOOT_NUM9              0.0f
#define TRIGGER_ONE_S_SHOOT_NUM10             0.0f
#define TRIGGER_REDUCTION_RATIO               0.0f
#define TRIGGER_BLOCKED_CURRENT               0

/* Pitch 位置环 PID。 */
#define PITCH_POSITION_PID_MAX_OUT            0.0f
#define PITCH_POSITION_PID_MAX_IOUT           0.0f
#define PITCH_POSITION_PID_Deadband           0.0f
#define PITCH_POSITION_PID_KP                 0.0f
#define PITCH_POSITION_PID_KI                 0.0f
#define PITCH_POSITION_PID_KD                 0.0f
#define PITCH_POSITION_PID_I_KA               0.0f
#define PITCH_POSITION_PID_I_KB               0.0f
#define PITCH_POSITION_PID_OUT_Filter         0.0f
#define PITCH_POSITION_PID_D_Filter           0.0f
#define PITCH_POSITION_PID_ols_order          0
#define PITCH_POSITION_PID_IP                 0

/* Pitch 速度环 PID。 */
#define PITCH_SPEED_PID_MAX_OUT               0.0f
#define PITCH_SPEED_PID_MAX_IOUT              0.0f
#define PITCH_SPEED_PID_Deadband              0.0f
#define PITCH_SPEED_PID_KP                    0.0f
#define PITCH_SPEED_PID_KI                    0.0f
#define PITCH_SPEED_PID_KD                    0.0f
#define PITCH_SPEED_PID_I_KA                  0.0f
#define PITCH_SPEED_PID_I_KB                  0.0f
#define PITCH_SPEED_PID_OUT_Filter            0.0f
#define PITCH_SPEED_PID_D_Filter              0.0f
#define PITCH_SPEED_PID_ols_order             0
#define PITCH_SPEED_PID_IP                    0

/* Yaw 位置环 PID。 */
#define Yaw_POSITION_PID_MAX_OUT              0.0f
#define Yaw_POSITION_PID_MAX_IOUT             0.0f
#define Yaw_POSITION_PID_Deadband             0.0f
#define Yaw_POSITION_PID_KP                   0.0f
#define Yaw_POSITION_PID_KI                   0.0f
#define Yaw_POSITION_PID_KD                   0.0f
#define Yaw_POSITION_PID_I_KA                 0.0f
#define Yaw_POSITION_PID_I_KB                 0.0f
#define Yaw_POSITION_PID_OUT_Filter           0.0f
#define Yaw_POSITION_PID_D_Filter             0.0f
#define Yaw_POSITION_PID_ols_order            0
#define Yaw_POSITION_PID_IP                   0

/* Yaw 速度环 PID。 */
#define Yaw_SPEED_PID_MAX_OUT                 0.0f
#define Yaw_SPEED_PID_MAX_IOUT                0.0f
#define Yaw_SPEED_PID_Deadband                0.0f
#define Yaw_SPEED_PID_KP                      0.0f
#define Yaw_SPEED_PID_KI                      0.0f
#define Yaw_SPEED_PID_KD                      0.0f
#define Yaw_SPEED_PID_I_KA                    0.0f
#define Yaw_SPEED_PID_I_KB                    0.0f
#define Yaw_SPEED_PID_OUT_Filter              0.0f
#define Yaw_SPEED_PID_D_Filter                0.0f
#define Yaw_SPEED_PID_ols_order               0
#define Yaw_SPEED_PID_IP                      0

/* 视觉模式 Yaw PID。 */
#define Yaw_POSITION_VisualR_PID_MAX_OUT      0.0f
#define Yaw_POSITION_VisualR_PID_MAX_IOUT     0.0f
#define Yaw_POSITION_VisualR_PID_Deadband     0.0f
#define Yaw_POSITION_VisualR_PID_KP           0.0f
#define Yaw_POSITION_VisualR_PID_KI           0.0f
#define Yaw_POSITION_VisualR_PID_KD           0.0f
#define Yaw_POSITION_VisualR_PID_I_KA         0.0f
#define Yaw_POSITION_VisualR_PID_I_KB         0.0f
#define Yaw_POSITION_VisualR_PID_OUT_Filter   0.0f
#define Yaw_POSITION_VisualR_PID_D_Filter     0.0f
#define Yaw_POSITION_VisualR_PID_ols_order    0
#define Yaw_POSITION_VisualR_PID_IP           0

#define Yaw_SPEED_PID_VisualR_MAX_OUT         0.0f
#define Yaw_SPEED_PID_VisualR_MAX_IOUT        0.0f
#define Yaw_SPEED_PID_VisualR_Deadband        0.0f
#define Yaw_SPEED_PID_VisualR_KP              0.0f
#define Yaw_SPEED_PID_VisualR_KI              0.0f
#define Yaw_SPEED_PID_VisualR_KD              0.0f
#define Yaw_SPEED_PID_VisualR_I_KA            0.0f
#define Yaw_SPEED_PID_VisualR_I_KB            0.0f
#define Yaw_SPEED_PID_VisualR_OUT_Filter      0.0f
#define Yaw_SPEED_PID_VisualR_D_Filter        0.0f
#define Yaw_SPEED_PID_VisualR_ols_order       0
#define Yaw_SPEED_PID_VisualR_IP              0

/* 吊射模式 Yaw PID。 */
#define Yaw_POSITION_Drop_PID_MAX_OUT         0.0f
#define Yaw_POSITION_Drop_PID_MAX_IOUT        0.0f
#define Yaw_POSITION_Drop_PID_Deadband        0.0f
#define Yaw_POSITION_Drop_PID_KP              0.0f
#define Yaw_POSITION_Drop_PID_KI              0.0f
#define Yaw_POSITION_Drop_PID_KD              0.0f
#define Yaw_POSITION_Drop_PID_I_KA            0.0f
#define Yaw_POSITION_Drop_PID_I_KB            0.0f
#define Yaw_POSITION_Drop_PID_OUT_Filter      0.0f
#define Yaw_POSITION_Drop_PID_D_Filter        0.0f
#define Yaw_POSITION_Drop_PID_ols_order       0
#define Yaw_POSITION_Drop_PID_IP              0

#define Yaw_SPEED_PID_Drop_MAX_OUT            0.0f
#define Yaw_SPEED_PID_Drop_MAX_IOUT           0.0f
#define Yaw_SPEED_PID_Drop_Deadband           0.0f
#define Yaw_SPEED_PID_Drop_KP                 0.0f
#define Yaw_SPEED_PID_Drop_KI                 0.0f
#define Yaw_SPEED_PID_Drop_KD                 0.0f
#define Yaw_SPEED_PID_Drop_I_KA               0.0f
#define Yaw_SPEED_PID_Drop_I_KB               0.0f
#define Yaw_SPEED_PID_Drop_OUT_Filter         0.0f
#define Yaw_SPEED_PID_Drop_D_Filter           0.0f
#define Yaw_SPEED_PID_Drop_ols_order           0
#define Yaw_SPEED_PID_Drop_IP                  0

/* 视觉模式 Pitch PID。 */
#define PITCH_POSITION_PID_VisualR_MAX_OUT     0.0f
#define PITCH_POSITION_PID_VisualR_MAX_IOUT    0.0f
#define PITCH_POSITION_PID_VisualR_Deadband    0.0f
#define PITCH_POSITION_PID_VisualR_KP          0.0f
#define PITCH_POSITION_PID_VisualR_KI          0.0f
#define PITCH_POSITION_PID_VisualR_KD          0.0f
#define PITCH_POSITION_PID_VisualR_I_KA        0.0f
#define PITCH_POSITION_PID_VisualR_I_KB        0.0f
#define PITCH_POSITION_PID_VisualR_OUT_Filter  0.0f
#define PITCH_POSITION_PID_VisualR_D_Filter    0.0f
#define PITCH_POSITION_PID_VisualR_ols_order   0
#define PITCH_POSITION_PID_VisualR_IP          0

#define PITCH_SPEED_PID_VisualR_MAX_OUT        0.0f
#define PITCH_SPEED_PID_VisualR_MAX_IOUT       0.0f
#define PITCH_SPEED_PID_VisualR_Deadband       0.0f
#define PITCH_SPEED_PID_VisualR_KP             0.0f
#define PITCH_SPEED_PID_VisualR_KI             0.0f
#define PITCH_SPEED_PID_VisualR_KD             0.0f
#define PITCH_SPEED_PID_VisualR_I_KA           0.0f
#define PITCH_SPEED_PID_VisualR_I_KB           0.0f
#define PITCH_SPEED_PID_VisualR_OUT_Filter     0.0f
#define PITCH_SPEED_PID_VisualR_D_Filter       0.0f
#define PITCH_SPEED_PID_VisualR_ols_order      0
#define PITCH_SPEED_PID_VisualR_IP             0

/* 拨弹轮与摩擦轮 PID。 */
#define TRIGGER_ANGLE_PID_KP                   0.0f
#define TRIGGER_ANGLE_PID_KI                   0.0f
#define TRIGGER_ANGLE_PID_KD                   0.0f
#define TRIGGER_ANGLE_PID_MAX_OUT              0.0f
#define TRIGGER_ANGLE_PID_MAX_IOUT             0.0f
#define TRIGGER_ANGLE_PID_BAND_I               0.0f

#define TRIGGER_SPEED_PID_KP                   0.0f
#define TRIGGER_SPEED_PID_KI                   0.0f
#define TRIGGER_SPEED_PID_KD                   0.0f
#define TRIGGER_SPEED_PID_MAX_OUT              0.0f
#define TRIGGER_SPEED_PID_MAX_IOUT             0.0f
#define TRIGGER_SPEED_PID_BAND_I               0.0f

#define FRIC1_SPEED_PID_KP                     0.0f
#define FRIC1_SPEED_PID_KI                     0.0f
#define FRIC1_SPEED_PID_KD                     0.0f
#define FRIC1_PID_MAX_OUT                      0.0f
#define FRIC1_PID_MAX_IOUT                     0.0f
#define FRIC1_PID_BAND_I                       0.0f

#define FRIC2_SPEED_PID_KP                     0.0f
#define FRIC2_SPEED_PID_KI                     0.0f
#define FRIC2_SPEED_PID_KD                     0.0f
#define FRIC2_PID_MAX_OUT                      0.0f
#define FRIC2_PID_MAX_IOUT                     0.0f
#define FRIC2_PID_BAND_I                       0.0f

#define FRIC3_SPEED_PID_KP                     0.0f
#define FRIC3_SPEED_PID_KI                     0.0f
#define FRIC3_SPEED_PID_KD                     0.0f
#define FRIC3_PID_MAX_OUT                      0.0f
#define FRIC3_PID_MAX_IOUT                     0.0f
#define FRIC3_PID_BAND_I                       0.0f

/* 丝杆 Pitch 机构 PID。 */
#define SPITCH_SPEED_PID_KP                    0.0f
#define SPITCH_SPEED_PID_KI                    0.0f
#define SPITCH_SPEED_PID_KD                    0.0f
#define SPITCH_SPEED_PID_MAX_OUT               0.0f
#define SPITCH_SPEED_PID_MAX_IOUT              0.0f
#define SPITCH_SPEED_PID_BAND_I                0.0f

#define SPITCH_POSITION_PID_KP                 0.0f
#define SPITCH_POSITION_PID_KI                 0.0f
#define SPITCH_POSITION_PID_KD                 0.0f
#define SPITCH_POSITION_PID_MAX_OUT            0.0f
#define SPITCH_POSITION_PID_MAX_IOUT           0.0f
#define SPITCH_POSITION_PID_BAND_I             0.0f

#define SPITCH_SPEED_PID_VisualR_KP            0.0f
#define SPITCH_SPEED_PID_VisualR_KI            0.0f
#define SPITCH_SPEED_PID_VisualR_KD            0.0f
#define SPITCH_SPEED_PID_VisualR_MAX_OUT       0.0f
#define SPITCH_SPEED_PID_VisualR_MAX_IOUT      0.0f
#define SPITCH_SPEED_PID_VisualR_BAND_I        0.0f

#define SPITCH_POSITION_PID_VisualR_KP         0.0f
#define SPITCH_POSITION_PID_VisualR_KI         0.0f
#define SPITCH_POSITION_PID_VisualR_KD         0.0f
#define SPITCH_POSITION_PID_VisualR_MAX_OUT    0.0f
#define SPITCH_POSITION_PID_VisualR_MAX_IOUT   0.0f
#define SPITCH_POSITION_PID_VisualR_BAND_I     0.0f

/* 云台跟随底盘 PID。 */
#define GIMBAL_CHASSIS_FOLLOW_PID_KP           0.0f
#define GIMBAL_CHASSIS_FOLLOW_PID_KP3          0.0f
#define GIMBAL_CHASSIS_FOLLOW_PID_KI           0.0f
#define GIMBAL_CHASSIS_FOLLOW_PID_KD           0.0f
#define GIMBAL_CHASSIS_FOLLOW_PID_MAX_OUT      0.0f
#define GIMBAL_CHASSIS_FOLLOW_PID_MAX_IOUT     0.0f
#define GIMBAL_CHASSIS_FOLLOW_PID_BAND_I       0.0f

/* 底盘几何参数与输入比例。 */
#define Gimbal_Motor_Yaw_Offset_RAD            0.0f
#define Chassis_Forward_RAD                    0.0f
#define Chassis_Reverse_RAD                    0.0f
#define Chassis_Forward_ECD                    0.0f
#define Chassis_Reverse_ECD                    0.0f

#define Leg0_max                              0.0f
#define Leg0_min                              0.0f
#define Leg0_Angle_max                        0.0f
#define Leg0_Angle_min                        0.0f
#define Leg1_max                              0.0f
#define Leg1_min                              0.0f
#define Leg1_Angle_max                        0.0f
#define Leg1_Angle_min                        0.0f
#define L_SET_RC_SEN                          0.0f

#define CHASSIS_VX_RC_SEN                     0.0f
#define CHASSIS_VY_RC_SEN                     0.0f
#define CHASSIS_ANGLE_Z_RC_SEN                0.0f
#define CHASSIS_WZ_RC_SEN                     0.0f

#define CHASSIS_SPEED_GEAR_0                  {0.0f, 0.0f, 0.0f}
#define CHASSIS_SPEED_GEAR_1                  {0.0f, 0.0f, 0.0f}
#define CHASSIS_SPEED_GEAR_2                  {0.0f, 0.0f, 0.0f}
#define CHASSIS_SPEED_GEAR_3                  {0.0f, 0.0f, 0.0f}

#define CHASSIS_RC_DEADLINE                   0
#define MOTOR_SPEED_TO_CHASSIS_SPEED_VX       0.0f
#define MOTOR_SPEED_TO_CHASSIS_SPEED_VY       0.0f
#define MOTOR_SPEED_TO_CHASSIS_SPEED_WZ       0.0f
#define MOTOR_DISTANCE_TO_CENTER              0.0f

/* 任务周期属于运行配置，不作为实车调参项归零。 */
#define CHASSIS_CONTROL_TIME_MS               1U
#define CHASSIS_CONTROL_TIME                  CHASSIS_CONTROL_TIME_MS
#define CHASSIS_CONTROL_FREQUENCE             500U

#define MAX_MOTOR_3508_CAN_CURRENT            0.0f
#define MAX_MOTOR_6020_CAN_CURRENT            0.0f
#define M3508_MOTOR_RPM_TO_VECTOR             0.0f
#define CHASSIS_MOTOR_RPM_TO_VECTOR_SEN       M3508_MOTOR_RPM_TO_VECTOR
#define DM3519_Reduction                      0.0f
#define DM_Wheel_Radius                       0.0f

#define MAX_WHEEL_SPEED                       0.0f
#define NORMAL_MAX_CHASSIS_SPEED_X            0.0f
#define NORMAL_MAX_CHASSIS_SPEED_Y            0.0f
#define NORMAL_MAX_CHASSIS_SPEED_Z            0.0f
#define CHASSIS_WZ_SET_SCALE                  0.0f
#define Fric_Set_Frame_Period                 0.0f

/* 底盘功率控制 PID。 */
#define POWER_BUFFER_PID_KP                   0.0f
#define POWER_BUFFER_PID_KI                   0.0f
#define POWER_BUFFER_PID_KD                   0.0f
#define POWER_BUFFER_PID_MAX_OUT              0.0f
#define POWER_BUFFER_PID_MAX_IOUT             0.0f
#define POWER_BUFFER_PID_BAND_I               0.0f

/* 底盘电机速度环 PID。 */
#define FRONT0_MOTOR_SPEED_PID_KP             0.0f
#define FRONT0_MOTOR_SPEED_PID_KI             0.0f
#define FRONT0_MOTOR_SPEED_PID_KD             0.0f
#define FRONT0_MOTOR_SPEED_PID_MAX_OUT        0.0f
#define FRONT0_MOTOR_SPEED_PID_MAX_IOUT       0.0f
#define FRONT0_MOTOR_SPEED_PID_BAND_I         0.0f

#define FRONT1_MOTOR_SPEED_PID_KP             0.0f
#define FRONT1_MOTOR_SPEED_PID_KI             0.0f
#define FRONT1_MOTOR_SPEED_PID_KD             0.0f
#define FRONT1_MOTOR_SPEED_PID_MAX_OUT        0.0f
#define FRONT1_MOTOR_SPEED_PID_MAX_IOUT       0.0f
#define FRONT1_MOTOR_SPEED_PID_BAND_I         0.0f

#define REAR_MOTOR_SPEED_PID_KP               0.0f
#define REAR_MOTOR_SPEED_PID_KI               0.0f
#define REAR_MOTOR_SPEED_PID_KD               0.0f
#define REAR_MOTOR_SPEED_PID_MAX_OUT          0.0f
#define REAR_MOTOR_SPEED_PID_MAX_IOUT         0.0f
#define REAR_MOTOR_SPEED_PID_BAND_I           0.0f

static const float Motor_K[4][6] =
{
	{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
	{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
	{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
	{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
};

/* 底盘跟随 PID。 */
#define CHASSIS_FOLLOW_GIMBAL_PID_KP          0.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_KI          0.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_KD          0.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_MAX_OUT     0.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_MAX_IOUT    0.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_BAND_I      0.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_KP2         0.0f

#define Roll_Frame_Period                     0.0f
#define L0_Frame_Period                       0.0f
#define Vx_Set_Frame_Period                   0.0f
#define Vy_Set_Frame_Period                   0.0f
#define TOP_Frame_Period                      0.0f

/* 腿部控制 PID。 */
#define LEG_GC_PID_KP                         0.0f
#define LEG_GC_PID_KI                         0.0f
#define LEG_GC_PID_KD                         0.0f
#define LEG_GC_PID_MAX_OUT                    0.0f
#define LEG_GC_PID_MAX_IOUT                   0.0f
#define LEG_GC_PID_BAND_I                     0.0f

#define LEG_L0_PID_KP                         0.0f
#define LEG_L0_PID_KI                         0.0f
#define LEG_L0_PID_KD                         0.0f
#define LEG_L0_PID_MAX_OUT                    0.0f
#define LEG_L0_PID_MAX_IOUT                   0.0f
#define LEG_L0_PID_BAND_I                     0.0f

#define LEG_L1_PID_KP                         0.0f
#define LEG_L1_PID_KI                         0.0f
#define LEG_L1_PID_KD                         0.0f
#define LEG_L1_PID_MAX_OUT                    0.0f
#define LEG_L1_PID_MAX_IOUT                   0.0f
#define LEG_L1_PID_BAND_I                     0.0f

#define LEG_SPEED_PID_KP                      0.0f
#define LEG_SPEED_PID_KI                      0.0f
#define LEG_SPEED_PID_KD                      0.0f
#define LEG_SPEED_PID_MAX_OUT                 0.0f
#define LEG_SPEED_PID_MAX_IOUT                0.0f
#define LEG_SPEED_PID_BAND_I                  0.0f

#define LEG_ROLL_PID_KP                       0.0f
#define LEG_ROLL_PID_KI                       0.0f
#define LEG_ROLL_PID_KD                       0.0f
#define LEG_ROLL_PID_MAX_OUT                  0.0f
#define LEG_ROLL_PID_MAX_IOUT                 0.0f
#define LEG_ROLL_PID_BAND_I                   0.0f

/* Exactly one chassis and one robot role must be explicitly selected. */
#if (defined(useBalance) + defined(useMecanum) + defined(useSteering)) != 1
#error "Select exactly one chassis in app_robot_selection.h"
#endif
#if (defined(useInfantry) + defined(useHero)) != 1
#error "Select exactly one robot role in app_robot_selection.h"
#endif

typedef enum
{
	FaultData = 0x00,
	CanData1,
	CanData2,
	CanData3,
	SerialData1,
	SerialData3,
	SerialData4,
	SerialData5,
	SerialData7,
	SerialData8,
	SerialData10,
	RCData,
	RefereeData,
	GyroData,
	MessageData,
	GimbalData,
	ChassisData,
	UIdrawData,
	CorrespondenceData,
	SupercapData,
	ID_e_count
} ID_e;

typedef struct
{
	ID_e Data_ID;
	void *Data_Ptr;
} ID_Data_t;

extern ID_Data_t ID_Data[ID_e_count];

void Prefence_Init(void);

#endif /* __APP_PREFERENCE_H */
