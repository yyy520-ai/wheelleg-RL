
#ifndef __PROTOCOL_JUDGEMENT_H
#define __PROTOCOL_JUDGEMENT_H

#include "cmsis_os2.h"                  // ::CMSIS:RTOS2
#include "string.h"


//u8 SendBuff[SEND_BUF_SIZE];
#define FrameHeader_Len         5 
#define JudgeFrameHeader        0xA5        //֡ͷ

typedef __packed struct
{
	uint8_t SOF;
	uint16_t DataLength;
	uint8_t	Seq;
	uint8_t	CRC8;//֡ͷCRC8;
}tMsg_head;

#define CMD_LEN      2    //cmdid bytes
#define CRC_LEN      2    //crc16 bytes
#define HEADER_LEN   sizeof(tMsg_head) 

typedef enum
{
	CmdID_0x0001 = 0x0001,
	CmdID_0x0002 = 0x0002,
	CmdID_0x0003 = 0x0003,
	CmdID_0x0101 = 0x0101,
	CmdID_0x0104 = 0x0104,
	CmdID_0x0201 = 0x0201,
	CmdID_0x0202 = 0x0202,
	CmdID_0x0203 = 0x0203,
	CmdID_0x0204 = 0x0204,
	CmdID_0x0206 = 0x0206,
	CmdID_0x0207 = 0x0207,
	CmdID_0x0208 = 0x0208,
	CmdID_0x0209 = 0x0209,
	CmdID_0x0301 = 0x0301,

}Msg_CmdID;


typedef __packed struct
{
	uint8_t  game_type : 4;
	uint8_t  game_progress : 4;
	uint16_t stage_remain_time;
	uint64_t SyncTimeStamp;
}ext_game_status_t;


typedef struct
{
	uint8_t winner;
}ext_game_result_t;

/*cmid=0x0003*/
typedef __packed struct
{

	uint16_t red_1_robot_HP;
	uint16_t red_2_robot_HP;
	uint16_t red_3_robot_HP;
	uint16_t red_4_robot_HP;
	uint16_t damage_difference; 
	uint16_t red_7_robot_HP;
	uint16_t ally_outpost_HP;  
	uint16_t ally_base_HP; 
	uint16_t enemy_outpost_HP; 
	uint16_t enemy_base_HP; 
}ext_game_robot_HP_t;

typedef struct
{
	uint8_t dart_belong;
	uint16_t stage_remaining_time;
} ext_dart_status_t;

typedef __packed struct
{
	uint8_t level;
	uint8_t foul_robot_id;
}ext_referee_warning_t;

typedef __packed struct
 {
 	uint8_t  robot_id;
 	uint8_t  robot_level;
 	uint16_t current_HP;
 	uint16_t maximum_HP;
 	uint16_t shooter_barrel_cooling_value;
 	uint16_t shooter_barrel_heat_limit;
 	uint16_t chassis_power_limit;
	float bullet_speed_limit;
 	uint8_t  power_management_gimbal_output : 1;
 	uint8_t  power_management_chassis_output : 1;
 	uint8_t  power_management_shooter_output : 1;

}ext_game_robot_status_t;

typedef __packed struct 
{ 
 uint8_t recovery_buff;
 uint8_t cooling_buff;
 uint8_t defence_buff;
 uint8_t vulnerability_buff;
 uint16_t attack_buff;
 uint8_t remaining_energy; 
}ext_buff_t;
/*
 remaining_energy; 
*/


typedef __packed struct
{
	uint8_t bullet_type;
	uint8_t shooter_id;
	uint8_t bullet_freq;
	float bullet_speed;
}ext_shoot_data_t;


typedef __packed struct
{
    uint16_t projectile_allowance_17mm;
    uint16_t projectile_allowance_42mm;
    uint16_t remaining_gold_coin;
    uint16_t projectile_allowance_fortress;
}projectile_allowance_t;

typedef enum
{
	Robot_Status_ID = 0x0201,
	power_heat_data_ID = 0x0202,
	robot_hurt_ID = 0x0206,
	shoot_data_ID = 0x0207,
	student_interactive_header_ID = 0x0301,
} Judege_Cmd_ID;

typedef enum
{
	GameInfo = 0x0001,
	RealBloodChangedData,
	RealShootData,
	SelfDefinedData = 0x0100,
	Wrong = 0x1301
}tCmdID;

typedef __packed struct
{
	float data1;
	float data2;
	float data3;
	uint8_t mask;
}tSelfDefineInfo;

typedef  __packed struct
{
	float data1;
	float data2;
	float data3;
	uint8_t mask;
}SelfDefineInfo_t;

typedef __packed struct
{
	uint16_t rxCmdId;
	uint16_t data_id;
	uint16_t send_id;
	uint16_t receive_id;
} id_data_t;


typedef __packed struct
{
	tMsg_head Header;
	id_data_t    id;
	float data1;
	float data2;
	float data3;
	uint8_t masks;
	uint16_t crc_16;
} client_custom_data_t;

typedef __packed struct
{

 uint16_t reserved1;
 uint16_t reserved2;
 float    reserved3;
 uint16_t buffer_energy;
 uint16_t shooter_17mm_1_barrel_heat;
 uint16_t shooter_17mm_2_barrel_heat;
 uint16_t shooter_42mm_barrel_heat;
}ext_power_heat_data_t;

//RFID
typedef __packed struct 
{ 
 uint32_t rfid_status; 
}ext_rfid_status_t;
typedef __packed struct 
{ 
 uint8_t Rfid_Status[32]; 
}Rfid_Status;


typedef __packed struct
{
	float x;
	float y;
	float yaw;
}ext_game_robot_pos_t;

typedef struct
{
	tMsg_head                     judgedatahead;
	uint16_t                      rxCmdId;
	ext_game_robot_status_t       game_robot_state;
	ext_game_status_t             game_status;
	ext_game_robot_HP_t           game_robot_HP;
	ext_power_heat_data_t         power_heat_data;
	ext_buff_t                    buff_t;
	ext_shoot_data_t	            shoot_data;
	ext_game_robot_pos_t          game_robot_pos;
	ext_referee_warning_t         referee_warning;
	ext_rfid_status_t             rfid_status_t;
	projectile_allowance_t        projectile_allowance;
	client_custom_data_t          robot_data;
	client_custom_data_t          userinfo;
}judge_type_t;

typedef __packed struct
{
	tMsg_head       FrameHeader;
	tCmdID          CmdID;
	tSelfDefineInfo SelfDefineInfo;
	uint16_t        CRC16;
}tFrame;

typedef __packed struct 
{ 
  uint16_t data_cmd_id; 
  uint16_t sender_id; 
  uint16_t receiver_id; 
  uint8_t user_data[112];
}robot_interaction_data_t; 

typedef __packed struct
{
	uint16_t data_cmd_id;
	uint16_t sender_ID;
	uint16_t receiver_ID;
}ext_student_interactive_header_data_t;


typedef __packed struct
{
	tMsg_head       											 Map_head;
	uint16_t         											 CmdID;
	uint16_t         											 Target_Robot_ID;
	float 																 Target_Position_x;
	float 																 Target_Position_y;
	float																	 Reserverd;
	uint16_t        											 CRC16;
}map_data_struct_t;


#define RX_BUF_NUM   1000u
#define TX_BUF_NUM   512u

extern	tMsg_head                    judgedatahead;
extern  SelfDefineInfo_t             SelfDefineInfo;
extern  tFrame						           tframe;
extern  judge_type_t                 judge_type;
extern  ext_shoot_data_t			       shoot_data_t;


void usart7_send_char(uint8_t c);
void Usart_SendBuff(uint8_t *buf, uint16_t len);
void chassis_to_judgeui(uint16_t txlen);
const judge_type_t *get_robo_data_Point();
extern void usart7_DMA_init(void);
void uart7_dma_get(void);
void referee_data_solve(uint8_t *Rx_Message);

#endif /* __PROTOCOL_JUDGEMENT_H */
