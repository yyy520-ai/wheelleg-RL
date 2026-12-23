#include "Gimbal_Task.h"

Gimbal_Ctrl Gimbal;

Gimbal_Ctrl::Gimbal_Ctrl()
	: RC_Ptr(0), Data(), Flags(), Mode(GIMBAL_NO_MOVE), Last_Mode(GIMBAL_NO_MOVE)
{
}

void Gimbal_Task(void *argument)
{
	(void)argument;
	Gimbal.Gimbal_Init();

	for(;;)
	{
		Gimbal.Behaviour_Mode();
		Gimbal.Feedback_Update();
		Gimbal.Control();
		Gimbal.Control_loop();
		osDelay(GIMBAL_CONTROL_TIME);
	}
}

void Gimbal_Ctrl::Gimbal_Init(void)
{
	RC_Ptr = get_remote_control_point();
	Mode = GIMBAL_NO_MOVE;
	Last_Mode = GIMBAL_NO_MOVE;
}

void Gimbal_Ctrl::Behaviour_Mode(void)
{
	/* 在此选择云台工作模式。 */
}

void Gimbal_Ctrl::Feedback_Update(void)
{
	RC_Ptr = get_remote_control_point();
	Trigger.measure = CAN_Cmd.Trigger.Get_Motor_Measure_Pointer(0);
	for(uint8_t i = 0; i < 3; i++)
	{
		Fric[i].measure = CAN_Cmd.Fric.Get_Motor_Measure_Pointer(i);
	}
	/* 在此更新其他云台反馈。 */
}

void Gimbal_Ctrl::Control(void)
{
	Behaviour_Control(&Data.yaw_set, &Data.pitch_set);
	Flag_Behaviour_Control();
}

void Gimbal_Ctrl::Control_loop(void)
{
	/* 在此发送云台控制量。 */
}

void Gimbal_Ctrl::RC_to_Control(float *yaw_set, float *pitch_set)
{
	(void)yaw_set;
	(void)pitch_set;
}

void Gimbal_Ctrl::Behaviour_Control(float *yaw_set, float *pitch_set)
{
	RC_to_Control(yaw_set, pitch_set);
}

void Gimbal_Ctrl::Flag_Behaviour_Control(void)
{
}

Gimbal_Ctrl *get_gimbal_ctrl_pointer(void)
{
	return &Gimbal;
}

void rc_key_v_fresh_Gimbal(RC_ctrl_t *RC)
{
	Gimbal.RC.rc_key_v_set(RC);
}
