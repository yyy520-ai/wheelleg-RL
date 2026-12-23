#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H

#include "Message_Task.h"

#ifdef __cplusplus
extern "C" {
#endif

void Chassis_Task(void *argument);

#ifdef __cplusplus
}
#endif

typedef enum
{
	CHASSIS_NO_MOVE = 0,
	CHASSIS_NORMAL,
} chassis_mode_e;

struct Chassis_Velocity_t
{
	float vx;
	float vy;
	float wz;
	float vx_set;
	float vy_set;
	float wz_set;
};

struct Chassis_Data_t
{
	float vx_output;
	float vy_output;
	float wz_output;
};

struct Chassis_Ctrl_Flags_t
{
	bool Feedback_Valid;
	bool Control_Enabled;
};

class Chassis_Ctrl : public Statistic, public ValidData
{
public:
	Chassis_Ctrl();

	rc_key_c RC;
	const RC_ctrl_t *RC_Ptr;
	Chassis_Data_t Data;
	Chassis_Velocity_t Velocity;
	Chassis_Ctrl_Flags_t Flags;
	chassis_mode_e Mode;
	chassis_mode_e Last_Mode;

	void Chassis_Init(void);
	void Feedback_Update(void);
	void Control(void);
	void Behaviour_Mode(void);
	void Control_loop(void);

private:
	void RC_to_Control(float *vx_set, float *vy_set);
	void Behaviour_Control(float *vx_set, float *vy_set, float *wz_set);
	void Vector_to_Wheel_Speed(float *vx_set, float *vy_set, float *wz_set);
	void Flag_Behaviour_Control(void);
};

extern Chassis_Ctrl Chassis;
Chassis_Ctrl *get_chassis_ctrl_pointer(void);
void rc_key_v_fresh_Chassis(RC_ctrl_t *RC);

#endif /* CHASSIS_TASK_H */
