#ifndef GIMBAL_TASK_H
#define GIMBAL_TASK_H

#include "Message_Task.h"
#include "app_motor.h"

#ifdef __cplusplus
extern "C" {
#endif

void Gimbal_Task(void *argument);

#ifdef __cplusplus
}
#endif

#define GIMBAL_CONTROL_TIME 2U

typedef enum
{
	GIMBAL_NO_MOVE = 0,
	GIMBAL_NORMAL,
} gimbal_mode_e;

struct Gimbal_Data_t
{
	float yaw;
	float pitch;
	float yaw_set;
	float pitch_set;
	float yaw_output;
	float pitch_output;
	bool Visual_Target;
	bool Visual_Fire;
};

struct Gimbal_Motor_t
{
	const motor_measure_t *measure;
	float speed;
	float speed_set;
	float angle;
	float angle_set;
	int16_t output;
	uint32_t message_count;
	uint32_t last_message_count;
	float message_dt;
	bool error;
};

struct Gimbal_Ctrl_Flags_t
{
	bool Feedback_Valid;
	bool Control_Enabled;
};

class Gimbal_Ctrl : public Statistic, public ValidData
{
public:
	Gimbal_Ctrl();

	rc_key_c RC;
	const RC_ctrl_t *RC_Ptr;
	Gimbal_Data_t Data;
	Gimbal_Ctrl_Flags_t Flags;
	Gimbal_Motor_t Trigger;
	Gimbal_Motor_t Fric[3];
	gimbal_mode_e Mode;
	gimbal_mode_e Last_Mode;

	void Gimbal_Init(void);
	void Feedback_Update(void);
	void Control(void);
	void Behaviour_Mode(void);
	void Control_loop(void);

private:
	void RC_to_Control(float *yaw_set, float *pitch_set);
	void Behaviour_Control(float *yaw_set, float *pitch_set);
	void Flag_Behaviour_Control(void);
};

extern Gimbal_Ctrl Gimbal;
Gimbal_Ctrl *get_gimbal_ctrl_pointer(void);
void rc_key_v_fresh_Gimbal(RC_ctrl_t *RC);

#endif /* GIMBAL_TASK_H */
