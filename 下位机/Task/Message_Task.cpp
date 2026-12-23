#include "Message_Task.h"
#include "tasks.h"
#include "app_motor.h"
#include "mc02_remote.h"
#include <math.h>
#include <string.h>

Message_Ctrl Message;

Message_Ctrl::Message_Ctrl() : robo(0), RC_Ptr(0), Debug_FPS(0.0f)
{
}

extern "C" void Message_Init(void)
{
	Message.Init();
}

void CAN1_Rx_Task(void *argument)
{
	CanRxMsg frame;
	(void)argument;

	for(;;)
	{
		if(xQueueReceive(CAN1_Rx_Queue, &frame, portMAX_DELAY) == pdPASS)
		{
			Message.CAN1_Process(&frame);
		}
	}
}

void CAN2_Rx_Task(void *argument)
{
	CanRxMsg frame;
	(void)argument;

	for(;;)
	{
		if(xQueueReceive(CAN2_Rx_Queue, &frame, portMAX_DELAY) == pdPASS)
		{
			Message.CAN2_Process(&frame);
		}
	}
}

void CAN3_Rx_Task(void *argument)
{
	CanRxMsg frame;
	(void)argument;

	for(;;)
	{
		if(xQueueReceive(CAN3_Rx_Queue, &frame, portMAX_DELAY) == pdPASS)
		{
			Message.CAN3_Process(&frame);
		}
	}
}

void Serial_Rx_Task(void *argument)
{
	ID_Data_t message;
	(void)argument;

	for(;;)
	{
		if(xQueueReceive(Serial_Rx_Queue, &message, portMAX_DELAY) != pdPASS)
			continue;

		switch(message.Data_ID)
		{
		case SerialData1:
			Message.Serialx_Hook((uint8_t *)message.Data_Ptr, &Serial1_Ctrl);
			break;
		case SerialData3:
			Message.Serialx_Hook((uint8_t *)message.Data_Ptr, &Serial3_Ctrl);
			break;
		case SerialData4:
			Message.Serialx_Hook((uint8_t *)message.Data_Ptr, &Serial4_Ctrl);
			break;
		case SerialData5:
			Message.Serialx_Hook((uint8_t *)message.Data_Ptr, &Serial5_Ctrl);
			break;
		case SerialData7:
			Message.Serialx_Hook((uint8_t *)message.Data_Ptr, &Serial7_Ctrl);
			break;
		case SerialData8:
			Message.Serialx_Hook((uint8_t *)message.Data_Ptr, &Serial8_Ctrl);
			break;
		case SerialData10:
			Message.Serialx_Hook((uint8_t *)message.Data_Ptr, &Serial10_Ctrl);
			break;
		default:
			break;
		}
	}
}

void Referee_Rx_Task(void *argument)
{
	uint8_t *message;
	(void)argument;

	for(;;)
	{
		if(xQueueReceive(Referee_Rx_Queue, &message, portMAX_DELAY) == pdPASS)
		{
			referee_data_solve(&message[1]);
		}
	}
}

void DR16_Rx_Task(void *argument)
{
	uint8_t *message;
	(void)argument;

	for(;;)
	{
		if(xQueueReceive(DR16_Rx_Queue, &message, portMAX_DELAY) != pdPASS)
			continue;

		if(message[0] == 18)
		{
			sbus_to_rc(&message[1], Message.RC_Ptr);
		}
		else if(message[0] == 21 && message[1] == 0xA9 && message[2] == 0x53)
		{
			serial_to_rc(&message[1], Message.RC_Ptr);
		}
		else
		{
			continue;
		}

		if(RC_data_is_error(Message.RC_Ptr))
		{
			slove_data_error();
		}
		rc_key_v_fresh_Gimbal(Message.RC_Ptr);
		rc_key_v_fresh_Chassis(Message.RC_Ptr);
	}
}

void Message_Ctrl::Init(void)
{
	RC_Ptr = &RC_ctrl;
	robo = get_robo_data_Point();
	CAN_ALL_Init();
	Prefence_Init();
	MC02_Remote_Init();
	Serial_ALL_Init();
	Statistic_Init(1);
}

void Message_Ctrl::Hook(void)
{
	/* 每 1 ms 由 RTOSsystem_Task 调用一次（不是接收任务上下文）。
	   统计结果落到 Debug_FPS：调试器可直接 watch Message.Debug_FPS，
	   后续接 VOFA/OLED 上报时读这个字段即可，不必再动统计模块。 */
	Statistic_Update(xTaskGetTickCount());
	Debug_FPS = Get_FPS();
}

void Message_Ctrl::CAN1_Process(const CanRxMsg *frame)
{
	if(frame == 0)
		return;

	if(frame->StdId.u32 == CAN_CAP_GET_ID)
	{
		SuperCapR.situation = frame->Data[0];
		SuperCapR.mode = frame->Data[1];
		SuperCapR.power = (float)((uint16_t)(frame->Data[2] | (frame->Data[3] << 8))) * 0.1f;
		SuperCapR.power_all = (float)((uint16_t)(frame->Data[4] | (frame->Data[5] << 8))) * 0.1f;
		SuperCapR.energy = (uint8_t)sqrtf(frame->Data[6] * 8.0f);
		SuperCapR.power_limit = frame->Data[7];
		return;
	}
	(void)Motor_Devices.Process(&hfdcan1, frame);
	/* 在此分发其他 CAN1 设备反馈。 */
}

void Message_Ctrl::CAN2_Process(const CanRxMsg *frame)
{
	if(frame == 0)
		return;

	if(frame->StdId.u32 == CAN_IMU_EULER_ID)
	{
		Gimbal_IMU_data.Pitch_Angle.bytes[0] = frame->Data[0];
		Gimbal_IMU_data.Pitch_Angle.bytes[1] = frame->Data[1];
		Gimbal_IMU_data.Pitch_Gyro.bytes[0] = frame->Data[2];
		Gimbal_IMU_data.Pitch_Gyro.bytes[1] = frame->Data[3];
		Gimbal_IMU_data.Yaw_Angle.bytes[0] = frame->Data[4];
		Gimbal_IMU_data.Yaw_Angle.bytes[1] = frame->Data[5];
		Gimbal_IMU_data.Yaw_Gyro.bytes[0] = frame->Data[6];
		Gimbal_IMU_data.Yaw_Gyro.bytes[1] = frame->Data[7];

		float yaw = Gimbal_IMU_data.Yaw_Angle.value * CAN_IMU_ANGLE_SCALE;
		float error = yaw - Gyro_data.Last_YAW_angle;
		if(error > 270.0f)
			Gyro_data.Yaw_cycle--;
		else if(error < -270.0f)
			Gyro_data.Yaw_cycle++;

		Gyro_data.Yaw_angle = yaw + Gyro_data.Yaw_cycle * 360.0f;
		Gyro_data.Yaw_speed = Gimbal_IMU_data.Yaw_Gyro.value * CAN_IMU_GYRO_SCALE;
		Gyro_data.Pitch_angle = Gimbal_IMU_data.Pitch_Angle.value * CAN_IMU_ANGLE_SCALE;
		Gyro_data.Pitch_speed = Gimbal_IMU_data.Pitch_Gyro.value * CAN_IMU_GYRO_SCALE;
		Gyro_data.Last_YAW_angle = yaw;
		return;
	}

	if(frame->StdId.u32 == CAN_IMU_QUATERNION_ID)
	{
		Quat_R.q0.bytes[0] = frame->Data[0];
		Quat_R.q0.bytes[1] = frame->Data[1];
		Quat_R.q1.bytes[0] = frame->Data[2];
		Quat_R.q1.bytes[1] = frame->Data[3];
		Quat_R.q2.bytes[0] = frame->Data[4];
		Quat_R.q2.bytes[1] = frame->Data[5];
		Quat_R.q3.bytes[0] = frame->Data[6];
		Quat_R.q3.bytes[1] = frame->Data[7];
		return;
	}

	(void)Motor_Devices.Process(&hfdcan2, frame);
	/* 在此分发其他 CAN2 设备反馈。 */
}

void Message_Ctrl::CAN3_Process(const CanRxMsg *frame)
{
	if(frame == 0)
		return;

	(void)Motor_Devices.Process(&hfdcan3, frame);
	/* 在此分发其他 CAN3 设备反馈。 */
}

void Message_Ctrl::Serialx_Hook(uint8_t *data, Serialctrl *serial)
{
	if(data == 0 || serial == 0)
		return;

	if(serial == &DR16_SERIAL || serial == &KEYBOARD_MOUSE_CONTROL_SERIAL)
	{
		xQueueSend(DR16_Rx_Queue, &data, 0);
	}
	else if(serial == &JUDGE_SERIAL)
	{
		xQueueSend(Referee_Rx_Queue, &data, 0);
	}
	else if(serial == &VISUAL_SERIAL)
	{
		Visual_Serial_Hook(data);
	}
	else if(serial == &GYRO_SERIAL)
	{
		Gyro_Chassis_Hook(data);
	}
}

void Message_Ctrl::Visual_Serial_Hook(uint8_t *data)
{
	if(data == 0)
		return;

	memcpy(&VisualR, &data[1], sizeof(VisualR));
	if(Verify_CRC16_Check_Sum((uint8_t *)&VisualR, sizeof(VisualR)))
	{
		Visual.yaw = VisualR.yaw.value;
		Visual.pitch = VisualR.pitch.value;
		Visual.mode = VisualR.mode;
		Visual.valid = true;
		Gimbal.Data.Visual_Target = VisualR.mode != 0;
		Gimbal.Data.Visual_Fire = VisualR.mode == 2;
	}
}

void Message_Ctrl::Keyboard_Mouse_Control_Hook(uint8_t *data)
{
	(void)data;
}

void Message_Ctrl::Gyro_Chassis_Hook(uint8_t *data)
{
	(void)data;
}

void Message_Ctrl::Gyro_Gimbal_Serial_Hook(uint8_t *data)
{
	(void)data;
}

RC_ctrl_t *get_remote_control_point(void)
{
	return &RC_ctrl;
}

Message_Ctrl *get_message_ctrl_pointer(void)
{
	return &Message;
}

void rc_key_c::sum_key_count(int16_t pressed, count_num_key *key)
{
	if(key == 0)
		return;

	if(pressed && !key->key_flag)
	{
		key->key_flag = 1;
		key->single_latch = 1;
		if(key->last_count < 255)
			key->last_count++;
	}
	else if(!pressed)
	{
		key->key_flag = 0;
	}
}

void rc_key_c::clear_key_count(count_num_key *key)
{
	if(key == 0)
		return;
	key->key_flag = 0;
	key->single_latch = 0;
	key->last_count = 0;
}

bool rc_key_c::read_key_single(count_num_key *key)
{
	if(key == 0 || !key->single_latch)
		return false;
	key->single_latch = 0;
	return true;
}

bool rc_key_c::read_key_single(count_num_key *key, bool *state)
{
	if(state == 0)
		return false;
	if(read_key_single(key))
		*state = !*state;
	return *state;
}

bool rc_key_c::read_key_even(count_num_key *key)
{
	return key != 0 && key->key_flag != 0;
}

bool rc_key_c::read_key_even(count_num_key *key, bool *state)
{
	if(state == 0)
		return false;
	*state = read_key_even(key);
	return *state;
}

uint8_t rc_key_c::read_key(count_num_key *key, key_count_e mode, bool clear)
{
	if(key == 0)
		return 0;

	if(mode == count)
	{
		uint8_t value = key->last_count;
		if(clear)
			key->last_count = 0;
		return value;
	}
	if(mode == single)
		return clear ? read_key_single(key) : key->single_latch;
	if(mode == even)
		return read_key_even(key);
	return 0;
}

bool rc_key_c::read_key(count_num_key *key, key_count_e mode, bool *state)
{
	if(mode == single)
		return read_key_single(key, state);
	if(mode == even)
		return read_key_even(key, state);
	return state != 0 && *state;
}

bool rc_key_c::is_ctrl_active(void)
{
	return read_key_even(&Key.ctrl) || read_key_single(&Key.ctrl);
}

void rc_key_c::rc_key_v_set(RC_ctrl_t *RC)
{
	if(RC == 0)
		return;

	count_num_key *key = &Key.W;
	for(uint8_t i = 0; i < 16; i++)
	{
		sum_key_count((RC->key.v & ((uint16_t)1 << i)) != 0, key + i);
	}

	sum_key_count(RC->mouse.press_l, &Press.L);
	sum_key_count(RC->mouse.press_r, &Press.R);
	sum_key_count(RC->mouse.press_m, &Press.M);
}
