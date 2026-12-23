#include "app_motor.h"
#include "dev_can.h"
#include "Message_Task.h"
#include "Robot_Task.h"
#include "FreeRTOS.h"
#include "task.h"
CAN_Ctrl CAN_Cmd;
Motor_Registry Motor_Devices;
volatile uint32_t Motor_Registration_Error_Count = 0;
volatile motor_register_result_e Motor_Last_Registration_Error = MOTOR_REGISTER_OK;

static motor_register_result_e Registration_Failed(motor_register_result_e result)
{
	Motor_Registration_Error_Count++;
	Motor_Last_Registration_Error = result;
	return result;
}

static uint16_t DJI_First_Feedback_ID(uint32_t group_id)
{
	if(group_id == CAN_DJI_Motor_Group2_ID)
		return CAN_DJI_Motor1_ID;
	if(group_id == CAN_DJI_Motor_Group1_ID)
		return CAN_DJI_Motor5_ID;
	if(group_id == CAN_DJI_Motor_Group3_ID)
		return CAN_DJI_Motor9_ID;
	return 0;
}

Motor_Registry::Motor_Registry()
{
	Clear();
}

void Motor_Registry::Clear(void)
{
	dji_count = 0;
	dm_count = 0;

	for(uint8_t i = 0; i < MOTOR_REGISTRY_DJI_CAPACITY; i++)
	{
		dji_entries[i].motor = 0;
		dji_entries[i].first_feedback_id = 0;
		dji_entries[i].count = 0;
	}
	for(uint8_t i = 0; i < MOTOR_REGISTRY_DM_CAPACITY; i++)
	{
		dm_entries[i].motor = 0;
		dm_entries[i].feedback_id = 0;
	}
}

bool Motor_Registry::ID_In_Use(FDCAN_HandleTypeDef *CANx, uint16_t feedback_id) const
{
	for(uint8_t i = 0; i < dji_count; i++)
	{
		const dji_entry_t &entry = dji_entries[i];
		if(entry.motor->CANx == CANx &&
		   feedback_id >= entry.first_feedback_id &&
		   feedback_id < entry.first_feedback_id + entry.count)
			return true;
	}
	for(uint8_t i = 0; i < dm_count; i++)
	{
		if(dm_entries[i].motor->CANx == CANx && dm_entries[i].feedback_id == feedback_id)
			return true;
	}
	return false;
}

motor_register_result_e Motor_Registry::Register(Motor_CAN_Ctrl *motor)
{
    uint32_t group_id; uint8_t count;
    if(motor==0) return Registration_Failed(MOTOR_REGISTER_INVALID);
    motor->GetData(group_id,count);
    return Register(motor,DJI_First_Feedback_ID(group_id));
}

motor_register_result_e Motor_Registry::Register(Motor_CAN_Ctrl *motor, uint16_t first_feedback_id)
{
    uint32_t group_id; uint8_t count;
    uint16_t group_first, group_count;
    if(motor==0 || motor->CANx==0) return Registration_Failed(MOTOR_REGISTER_INVALID);
    motor->GetData(group_id,count);
    group_first=DJI_First_Feedback_ID(group_id);
    group_count=(group_id==CAN_DJI_Motor_Group3_ID) ? 3 : 4;
    if(!group_first || !count || first_feedback_id<group_first ||
       (uint32_t)first_feedback_id+count>(uint32_t)group_first+group_count)
        return Registration_Failed(MOTOR_REGISTER_INVALID);
	if(dji_count >= MOTOR_REGISTRY_DJI_CAPACITY)
		return Registration_Failed(MOTOR_REGISTER_FULL);

	for(uint8_t i = 0; i < count; i++)
	{
		if(ID_In_Use(motor->CANx, (uint16_t)(first_feedback_id + i)))
			return Registration_Failed(MOTOR_REGISTER_CONFLICT);
	}

	dji_entries[dji_count].motor = motor;
	dji_entries[dji_count].first_feedback_id = first_feedback_id;
	dji_entries[dji_count].count = count;
	dji_count++;
	return MOTOR_REGISTER_OK;
}

motor_register_result_e Motor_Registry::Register(DM_Motor_CAN_Ctrl *motor, uint16_t feedback_id)
{
	if(motor == 0 || motor->CANx == 0 || feedback_id > 0x7ff)
		return Registration_Failed(MOTOR_REGISTER_INVALID);
	if(dm_count >= MOTOR_REGISTRY_DM_CAPACITY)
		return Registration_Failed(MOTOR_REGISTER_FULL);
	if(ID_In_Use(motor->CANx, feedback_id))
		return Registration_Failed(MOTOR_REGISTER_CONFLICT);

	dm_entries[dm_count].motor = motor;
	dm_entries[dm_count].feedback_id = feedback_id;
	dm_count++;
	return MOTOR_REGISTER_OK;
}

bool Motor_Registry::Process(FDCAN_HandleTypeDef *CANx, const CanRxMsg *frame)
{
	if(CANx == 0 || frame == 0)
		return false;

	for(uint8_t i = 0; i < dji_count; i++)
	{
		dji_entry_t &entry = dji_entries[i];
		if(entry.motor->CANx == CANx &&
		   frame->StdId.u32 >= entry.first_feedback_id &&
		   frame->StdId.u32 < entry.first_feedback_id + entry.count)
		{
			uint8_t index = (uint8_t)(frame->StdId.u32 - entry.first_feedback_id);
			motor_measure_t *measure = entry.motor->GetData(index);
			if(measure == 0)
				return false;
            taskENTER_CRITICAL();
			MA_get_motor_measure(measure, frame->Data);
            ++measure->feedback_count;
            measure->last_feedback_ms=HAL_GetTick();
            taskEXIT_CRITICAL();
			return true;
		}
	}

	for(uint8_t i = 0; i < dm_count; i++)
	{
		dm_entry_t &entry = dm_entries[i];
		if(entry.motor->CANx == CANx && frame->StdId.u32 == entry.feedback_id)
		{
            taskENTER_CRITICAL();
			Get_DM_Motor_Measure(entry.motor->GetData(), entry.motor->LIMIT, frame->Data);
            ++entry.motor->GetData()->feedback_count;
            entry.motor->GetData()->last_feedback_ms=HAL_GetTick();
            Motor_DM_Feedback_Updated(entry.motor,entry.motor->GetData()->last_feedback_ms);
            taskEXIT_CRITICAL();
			return true;
		}
	}
	return false;
}

int float_to_uint(float x, float x_min, float x_max, int bits){
    /// Converts a float to an unsigned int, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x-offset)*((float)((1<<bits)-1))/span);
    }
    
    
float uint_to_float(int x_int, float x_min, float x_max, int bits){
    /// converts unsigned int to float, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
    }

void Check_Motor_Error(uint32_t Motor_Message_count,uint32_t *Motor_Last_Message_count, uint8_t *Error_count,bool *Error_Flag) {
    if(Motor_Message_count - *Motor_Last_Message_count == 0)
			{
				(*Error_count)++;
			}else{
				*Error_count = 0;
				*Error_Flag = 0;
			}
		if(*Error_count >= 10)
		{
			*Error_Flag = 1;
		}
		*Motor_Last_Message_count = Motor_Message_count;
}

void CAN1_Send(CanRxMsg *FDCAN_RxID)
{
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	xQueueSendFromISR(CAN1_Rx_Queue, FDCAN_RxID, &xHigherPriorityTaskWoken);
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void CAN2_Send(CanRxMsg *FDCAN_RxID)
{
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	xQueueSendFromISR(CAN2_Rx_Queue, FDCAN_RxID, &xHigherPriorityTaskWoken);
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void CAN3_Send(CanRxMsg *FDCAN_RxID)
{
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	xQueueSendFromISR(CAN3_Rx_Queue, FDCAN_RxID, &xHigherPriorityTaskWoken);
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void CAN_ALL_Init(void)
{
	CAN1_Ctrl.attachInterrupt(CAN1_Send);
	CAN2_Ctrl.attachInterrupt(CAN2_Send);
	CAN3_Ctrl.attachInterrupt(CAN3_Send);

	Motor_Devices.Clear();
    /* Only register this robot's devices. Legacy Fric overlaps CAN2/0x201. */
	Motor_Register_User_Devices();
	/* Also expose failures if user registration code ignored a return value. */
	if(Motor_Registration_Error_Count != 0)
		Error_Handler();
}

void CAN_Ctrl::SendData(CANctrl *CANx_Ctrl, uint32_t StdID, const void *buf, uint8_t len)
{
	CANx_Ctrl->ChangeID(StdID);
	CANx_Ctrl->SendData(buf, len);
}

void CAN_Ctrl::SendData(FDCAN_HandleTypeDef *CANx, uint32_t StdID, const void *buf, uint8_t len)
{
	if (CANx == &hfdcan1)
	{
		SendData(&CAN1_Ctrl, StdID, buf, len);
	}
	if (CANx == &hfdcan2)
	{
		SendData(&CAN2_Ctrl, StdID, buf, len);
	}
	if (CANx == &hfdcan3)
	{
		SendData(&CAN3_Ctrl, StdID, buf, len);
	}
}
void CAN_Ctrl::SendData(Motor_CAN_Ctrl *Motor, int16_t Motor1, int16_t Motor2, int16_t Motor3, int16_t Motor4)
{
	FDCAN_HandleTypeDef *CANx;
	uint32_t StdID;
	uint8_t Num;
	uint8_t FDCAN_TxData[8];
	FDCAN_TxData[0] = Motor1 >> 8;
	FDCAN_TxData[1] = Motor1;
	FDCAN_TxData[2] = Motor2 >> 8;
	FDCAN_TxData[3] = Motor2;
	FDCAN_TxData[4] = Motor3 >> 8;
	FDCAN_TxData[5] = Motor3;
	FDCAN_TxData[6] = Motor4 >> 8;
	FDCAN_TxData[7] = Motor4;

	Motor->GetData(StdID, Num);
	CANx = Motor->CANx;
	SendData(CANx, StdID, FDCAN_TxData, 8);
}

void CAN_Ctrl::SendData(Motor_CAN_Ctrl *Motor, int16_t Motor1, int16_t Motor2, int16_t Motor3)
{
	FDCAN_HandleTypeDef *CANx;
	uint32_t StdID;
	uint8_t Num;
	uint8_t FDCAN_TxData[8];
	FDCAN_TxData[0] = Motor1 >> 8;
	FDCAN_TxData[1] = Motor1;
	FDCAN_TxData[2] = Motor2 >> 8;
	FDCAN_TxData[3] = Motor2;
	FDCAN_TxData[4] = Motor3 >> 8;
	FDCAN_TxData[5] = Motor3;
	FDCAN_TxData[6] = 0;
	FDCAN_TxData[7] = 0;

	Motor->GetData(StdID, Num);
	CANx = Motor->CANx;
	SendData(CANx, StdID, FDCAN_TxData, 6);
}

void CAN_Ctrl::SendData(Motor_CAN_Ctrl *Motor, int16_t Motor1, int16_t Motor2)
{
	FDCAN_HandleTypeDef *CANx;
	uint32_t StdID;
	uint8_t Num;
	uint8_t FDCAN_TxData[8];
	FDCAN_TxData[0] = Motor1 >> 8;
	FDCAN_TxData[1] = Motor1;
	FDCAN_TxData[2] = Motor2 >> 8;
	FDCAN_TxData[3] = Motor2;
	FDCAN_TxData[4] = 0;
	FDCAN_TxData[5] = 0;
	FDCAN_TxData[6] = 0;
	FDCAN_TxData[7] = 0;

	Motor->GetData(StdID, Num);
	CANx = Motor->CANx;
	SendData(CANx, StdID, FDCAN_TxData, 4);
}

void CAN_Ctrl::SendData(Motor_CAN_Ctrl *Motor,int16_t Motor1)
{
	FDCAN_HandleTypeDef *CANx;
	uint32_t StdID;
	uint8_t Num;
	uint8_t FDCAN_TxData[8];
	FDCAN_TxData[0] = Motor1 >> 8;
	FDCAN_TxData[1] = Motor1;
	FDCAN_TxData[2] = 0;
	FDCAN_TxData[3] = 0;
	FDCAN_TxData[4] = 0;
	FDCAN_TxData[5] = 0;
	FDCAN_TxData[6] = 0;
	FDCAN_TxData[7] = 0;

	Motor->GetData(StdID, Num);
	CANx = Motor->CANx;
	SendData(CANx, StdID, FDCAN_TxData, 2);
}

void CAN_Ctrl::DM_SendData(DM_Motor_CAN_Ctrl *DM_Motor,float P_des, float V_des,float KP_des,float KD_des,float T_ff)
{
	FDCAN_HandleTypeDef *CANx;
	uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
	uint32_t StdID;
	uint8_t  FDCAN_TxData[8];

	pos_tmp = float_to_uint(P_des, DM_Motor->LIMIT.P_MIN, DM_Motor->LIMIT.P_MAX, 16);
	vel_tmp = float_to_uint(V_des, DM_Motor->LIMIT.V_MIN, DM_Motor->LIMIT.V_MAX, 12);
	kp_tmp  = float_to_uint(KP_des,DM_Motor->LIMIT.KP_MIN,DM_Motor->LIMIT.KP_MAX,12);
	kd_tmp  = float_to_uint(KD_des,DM_Motor->LIMIT.KD_MIN,DM_Motor->LIMIT.KD_MAX,12);
	tor_tmp = float_to_uint(T_ff,  DM_Motor->LIMIT.T_MIN, DM_Motor->LIMIT.T_MAX, 12);

	FDCAN_TxData[0] = pos_tmp >> 8;
	FDCAN_TxData[1] = pos_tmp;
	FDCAN_TxData[2] = vel_tmp >> 4;
	FDCAN_TxData[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
	FDCAN_TxData[4] = kp_tmp;
	FDCAN_TxData[5] = (kd_tmp>>4);
	FDCAN_TxData[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
	FDCAN_TxData[7] = tor_tmp;

	DM_Motor->ID_GetData(StdID);
	CANx=DM_Motor->CANx;

	SendData(CANx,StdID,FDCAN_TxData,8);

}

void CAN_Ctrl::DM_SendData(DM_Motor_CAN_Ctrl *DM_Motor,float P_des, float V_des)
{

	FDCAN_HandleTypeDef *CANx;
	uint32_t StdID;
	uint8_t *pbuf, *vbuf;
	uint8_t FDCAN_TxData[8];
	
	DM_Motor->ID_GetData(StdID);
	CANx=DM_Motor->CANx;
	
	StdID = StdID + POS_MODE;
	
	pbuf=(uint8_t*)&P_des;
	vbuf=(uint8_t*)&V_des;
	FDCAN_TxData[0] = *pbuf;
	FDCAN_TxData[1] = *(pbuf+1);
	FDCAN_TxData[2] = *(pbuf+2);
	FDCAN_TxData[3] = *(pbuf+3);

	FDCAN_TxData[4] = *vbuf;
	FDCAN_TxData[5] = *(vbuf+1);
	FDCAN_TxData[6] = *(vbuf+2);
	FDCAN_TxData[7] = *(vbuf+3);
	
	CAN_Cmd.SendData(CANx, StdID, FDCAN_TxData,8);

}
void CAN_Ctrl::DM_SendData(DM_Motor_CAN_Ctrl *DM_Motor,float V_des)
{
	FDCAN_HandleTypeDef *CANx;
	uint32_t StdID;
	uint8_t *vbuf;
	uint8_t FDCAN_TxData[8];
	
	DM_Motor->ID_GetData(StdID);
	CANx=DM_Motor->CANx;
	StdID = StdID + SPEED_MODE;
	
	
	vbuf=(uint8_t*)&V_des;
	FDCAN_TxData[0] = *vbuf;
	FDCAN_TxData[1] = *(vbuf+1);
	FDCAN_TxData[2] = *(vbuf+2);
	FDCAN_TxData[3] = *(vbuf+3);

	CAN_Cmd.SendData(CANx,StdID,FDCAN_TxData,4);

}

void CAN_Ctrl::DM_Motor_UnEnable(DM_Motor_CAN_Ctrl *DM_Motor)
{
	
	FDCAN_HandleTypeDef *CANx;
	uint32_t StdID;

	DM_Motor->ID_GetData(StdID);
	CANx=DM_Motor->CANx;

	CAN_Cmd.SendData(CANx,StdID,LOCK_ID);
	
}
void CAN_Ctrl::DM_Motor_Enable(DM_Motor_CAN_Ctrl *DM_Motor)
{
	FDCAN_HandleTypeDef *CANx;
	uint32_t StdID;
	
	DM_Motor->ID_GetData(StdID);
	CANx=DM_Motor->CANx;
	
	SendData(CANx,StdID,START_ID);
}
void CAN_Ctrl::DM_Motor_clear_error(DM_Motor_CAN_Ctrl *DM_Motor)
{
	
	FDCAN_HandleTypeDef *CANx;
	uint32_t StdID;
	
	DM_Motor->ID_GetData(StdID);
	CANx=DM_Motor->CANx;
	
	SendData(CANx,StdID,ERR_ID);
	
}
void CAN_Ctrl::DM_Motor_SetZeroT(DM_Motor_CAN_Ctrl *DM_Motor)
{
	FDCAN_HandleTypeDef *CANx;
	uint32_t StdID;
	
	DM_Motor->ID_GetData(StdID);
	CANx=DM_Motor->CANx;
	CAN_Cmd.SendData(CANx,StdID,SETPOINT_ID);
}

void CAN_Ctrl::DM_Motor_UnEnable(DM_Motor_CAN_Ctrl *DM_Motor,uint8_t ID)
{
	
	FDCAN_HandleTypeDef *CANx;
	uint32_t StdID;

	DM_Motor->ID_GetData(StdID);
	CANx=DM_Motor->CANx;

	CAN_Cmd.SendData(CANx,StdID+ID,LOCK_ID);
	
}
void CAN_Ctrl::DM_Motor_Enable(DM_Motor_CAN_Ctrl *DM_Motor,uint8_t ID)
{
	FDCAN_HandleTypeDef *CANx;
	uint32_t StdID;
	
	DM_Motor->ID_GetData(StdID);
	CANx=DM_Motor->CANx;
	
	SendData(CANx,StdID+ID,START_ID);
}
void CAN_Ctrl::DM_Motor_clear_error(DM_Motor_CAN_Ctrl *DM_Motor,uint8_t ID)
{
	
	FDCAN_HandleTypeDef *CANx;
	uint32_t StdID;
	
	DM_Motor->ID_GetData(StdID);
	CANx=DM_Motor->CANx;
	
	SendData(CANx,StdID,ERR_ID);
	
}
void CAN_Ctrl::DM_Motor_SetZeroT(DM_Motor_CAN_Ctrl *DM_Motor,uint8_t ID)
{
	FDCAN_HandleTypeDef *CANx;
	uint32_t StdID;
	
	DM_Motor->ID_GetData(StdID);
	CANx=DM_Motor->CANx;
	CAN_Cmd.SendData(CANx,StdID+ID,SETPOINT_ID);
}

void CAN_Ctrl::SendData(FDCAN_HandleTypeDef *CANx,uint16_t id,uint8_t frame)
{
	uint32_t StdID;
	uint8_t Num;
	uint8_t FDCAN_TxData[8];
	
	FDCAN_TxData[0] = 0xFF;
	FDCAN_TxData[1] = 0xFF;
	FDCAN_TxData[2] = 0xFF;
	FDCAN_TxData[3] = 0xFF;
	FDCAN_TxData[4] = 0xFF;
	FDCAN_TxData[5] = 0xFF;
	FDCAN_TxData[6] = 0xFF;
	FDCAN_TxData[7] = frame;
	
	StdID=id;
	SendData(CANx, StdID, FDCAN_TxData, 8);
}






