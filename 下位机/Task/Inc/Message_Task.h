#ifndef MESSAGE_TASK_H
#define MESSAGE_TASK_H

#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "queue.h"

#include "app_preference.h"
#include "app_serial.h"
#include "dev_can.h"
#include "drivers_statistic.h"
#include "protocol_dbus.h"
#include "protocol_judgement.h"
#include "protocol_crc.h"

#ifdef __cplusplus
extern "C" {
#endif

void Message_Init(void);
void CAN1_Rx_Task(void *argument);
void CAN2_Rx_Task(void *argument);
void CAN3_Rx_Task(void *argument);
void Serial_Rx_Task(void *argument);
void Referee_Rx_Task(void *argument);
void DR16_Rx_Task(void *argument);

extern QueueHandle_t CAN1_Rx_Queue;
extern QueueHandle_t CAN2_Rx_Queue;
extern QueueHandle_t CAN3_Rx_Queue;
extern QueueHandle_t Serial_Rx_Queue;
extern QueueHandle_t Referee_Rx_Queue;
extern QueueHandle_t DR16_Rx_Queue;

RC_ctrl_t *get_remote_control_point(void);

#ifdef __cplusplus
}
#endif

typedef union
{
	uint8_t bytes[4];
	float value;
} visual_float_t;

#pragma pack(1)
struct Visual_Receive_Data_t
{
	uint8_t Header;
	uint8_t Header2;
	uint8_t mode;
	visual_float_t yaw;
	visual_float_t pitch;
	uint16_t crc16;
};
#pragma pack()

struct Visual_Data_t
{
	float yaw;
	float pitch;
	uint8_t mode;
	bool valid;
};

struct supercap_Receive_Data_t
{
	uint8_t situation;
	uint8_t mode;
	float power;
	float power_all;
	uint8_t energy;
	uint8_t power_limit;
};

#define CAN_IMU_EULER_ID       0x01U
#define CAN_IMU_QUATERNION_ID  0x22U
#define CAN_IMU_ANGLE_SCALE    0.005494505494505494f
#define CAN_IMU_GYRO_SCALE     0.0010652644360316953f

typedef union
{
	uint8_t bytes[2];
	int16_t value;
} imu_int16_t;

struct Can_Gimbal_IMU_Data_t
{
	imu_int16_t Pitch_Angle;
	imu_int16_t Pitch_Gyro;
	imu_int16_t Yaw_Angle;
	imu_int16_t Yaw_Gyro;
};

struct Can_Quat_receive_t
{
	imu_int16_t q0;
	imu_int16_t q1;
	imu_int16_t q2;
	imu_int16_t q3;
};

struct Gyro_RX_data_t
{
	float Yaw_cycle;
	float Last_YAW_angle;
	float Yaw_angle;
	float Yaw_speed;
	float Pitch_angle;
	float Pitch_speed;
};

typedef struct
{
	uint8_t key_flag;
	uint8_t single_latch;
	uint8_t last_count;
} count_num_key;

typedef enum
{
	single = 0,
	even,
	count,
} key_count_e;

struct rc_key_v_t
{
	count_num_key W;
	count_num_key S;
	count_num_key A;
	count_num_key D;
	count_num_key shift;
	count_num_key ctrl;
	count_num_key Q;
	count_num_key E;
	count_num_key R;
	count_num_key F;
	count_num_key G;
	count_num_key Z;
	count_num_key X;
	count_num_key C;
	count_num_key V;
	count_num_key B;
};

struct rc_press_t
{
	count_num_key L;
	count_num_key R;
	count_num_key M;
};

class rc_key_c
{
public:
	rc_key_v_t Key;
	rc_press_t Press;

	void rc_key_v_set(RC_ctrl_t *RC);
	uint8_t read_key(count_num_key *key, key_count_e mode, bool clear);
	bool read_key(count_num_key *key, key_count_e mode, bool *state);
	void clear_key_count(count_num_key *key);
	bool read_key_even(count_num_key *key);
	bool read_key_even(count_num_key *key, bool *state);
	bool is_ctrl_active(void);

private:
	bool read_key_single(count_num_key *key);
	bool read_key_single(count_num_key *key, bool *state);
	void sum_key_count(int16_t pressed, count_num_key *key);
};

class Message_Ctrl : public Statistic
{
public:
	Message_Ctrl();

	const judge_type_t *robo;
	RC_ctrl_t *RC_Ptr;
	Visual_Receive_Data_t VisualR;
	Visual_Data_t Visual;
	supercap_Receive_Data_t SuperCapR;
	Can_Gimbal_IMU_Data_t Gimbal_IMU_data;
	Can_Quat_receive_t Quat_R;
	Gyro_RX_data_t Gyro_data;

	/* 维护节拍统计：Hook 每 1 ms 更新，调试器直接 watch Message.Debug_FPS。 */
	volatile float Debug_FPS;

	void Init(void);
	void Hook(void);
	void CAN1_Process(const CanRxMsg *frame);
	void CAN2_Process(const CanRxMsg *frame);
	void CAN3_Process(const CanRxMsg *frame);
	void Serialx_Hook(uint8_t *data, Serialctrl *serial);

	void Visual_Serial_Hook(uint8_t *data);
	void Keyboard_Mouse_Control_Hook(uint8_t *data);
	void Gyro_Chassis_Hook(uint8_t *data);
	void Gyro_Gimbal_Serial_Hook(uint8_t *data);
};

extern Message_Ctrl Message;
Message_Ctrl *get_message_ctrl_pointer(void);

#endif /* MESSAGE_TASK_H */
