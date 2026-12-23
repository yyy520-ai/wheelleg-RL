#include "Chassis_Task.h"
#include "mc02_remote.h"
#include "mc02_feedback.h"
#include "mc02_hip_control.h"
#include "mc02_wheel_control.h"

Chassis_Ctrl Chassis;

Chassis_Ctrl::Chassis_Ctrl()
	: RC_Ptr(0), Data(), Velocity(), Flags(), Mode(CHASSIS_NO_MOVE), Last_Mode(CHASSIS_NO_MOVE)
{
}

void Chassis_Task(void *argument)
{
	(void)argument;
	Chassis.Chassis_Init();

	for(;;)
	{
		MC02_Remote_Poll();
		Chassis.Behaviour_Mode();
		Chassis.Feedback_Update();
		Chassis.Control();
		Chassis.Control_loop();
		osDelay(CHASSIS_CONTROL_TIME_MS);
	}
}

void Chassis_Ctrl::Chassis_Init(void)
{
	RC_Ptr = get_remote_control_point();
	Mode = CHASSIS_NO_MOVE;
	Last_Mode = CHASSIS_NO_MOVE;
    MC02_Feedback_Init();
    MC02_HipControl_Init();
    MC02_WheelControl_Init();
}

void Chassis_Ctrl::Behaviour_Mode(void)
{
	/* 在此选择底盘工作模式。 */
}

void Chassis_Ctrl::Feedback_Update(void)
{
	RC_Ptr = get_remote_control_point();
    MC02_Feedback_Poll(HAL_GetTick());
}

void Chassis_Ctrl::Control(void)
{
	Behaviour_Control(&Velocity.vx_set, &Velocity.vy_set, &Velocity.wz_set);
	Flag_Behaviour_Control();
}

void Chassis_Ctrl::Control_loop(void)
{
    MC02_HipControl_Poll(HAL_GetTick());
    MC02_WheelControl_Poll(HAL_GetTick());
}

void Chassis_Ctrl::RC_to_Control(float *vx_set, float *vy_set)
{
	(void)vx_set;
	(void)vy_set;
}

void Chassis_Ctrl::Behaviour_Control(float *vx_set, float *vy_set, float *wz_set)
{
	RC_to_Control(vx_set, vy_set);
#if defined(useBalance)
	/* A two-wheel balancing chassis cannot command lateral translation. */
	*vy_set = 0.0f;
#endif
	(void)wz_set;
}

void Chassis_Ctrl::Vector_to_Wheel_Speed(float *vx_set, float *vy_set, float *wz_set)
{
	(void)vx_set;
	(void)vy_set;
	(void)wz_set;
}

void Chassis_Ctrl::Flag_Behaviour_Control(void)
{
}

Chassis_Ctrl *get_chassis_ctrl_pointer(void)
{
	return &Chassis;
}

void rc_key_v_fresh_Chassis(RC_ctrl_t *RC)
{
	Chassis.RC.rc_key_v_set(RC);
}
