#include "app_motor_config.h"
#include "mc02_joint_state.h"
#define MC02_HIP(bus,id) DM_Motor_CAN_Ctrl(bus,id,DM_3519_P_MIN,DM_3519_P_MAX,DM_3519_V_MIN,DM_3519_V_MAX,DM_3519_T_MIN,DM_3519_T_MAX,DM_3519_KP_MIN,DM_3519_KP_MAX,DM_3519_KD_MIN,DM_3519_KD_MAX)
DM_Motor_CAN_Ctrl MC02_Hips[4]={
    MC02_HIP(&hfdcan2,0x01), MC02_HIP(&hfdcan2,0x02),
    MC02_HIP(&hfdcan1,0x03), MC02_HIP(&hfdcan1,0x04)
};
#undef MC02_HIP

/* Receive objects: each exposes local GetData(0). The explicit feedback IDs
 * below do not change the legacy DJI command-slot packing API. */
Motor_CAN_Ctrl MC02_Wheels[2]={
    Motor_CAN_Ctrl(&hfdcan2,CAN_DJI_Motor_Group2_ID,1),
    Motor_CAN_Ctrl(&hfdcan1,CAN_DJI_Motor_Group2_ID,1)
};
const motor_measure_t *MC02_WheelFeedback[2]={
    MC02_Wheels[0].Get_Motor_Measure_Pointer(0),
    MC02_Wheels[1].Get_Motor_Measure_Pointer(0)
};
const DM_Motor_measure_t *MC02_HipFeedback[4]={
    MC02_Hips[0].Get_DM_Motor_Measure_Pointer(),
    MC02_Hips[1].Get_DM_Motor_Measure_Pointer(),
    MC02_Hips[2].Get_DM_Motor_Measure_Pointer(),
    MC02_Hips[3].Get_DM_Motor_Measure_Pointer()
};

void Motor_DM_Feedback_Updated(DM_Motor_CAN_Ctrl *motor,uint32_t stamp_ms)
{
    for(uint8_t i=0;i<4;++i) if(motor==&MC02_Hips[i]) {
        MC02_Joints_Input(i,motor->GetData()->POS.fdata,stamp_ms); return;
    }
}

void Motor_Register_User_Devices(void)
{
    MC02_Joints_Init();
    for(unsigned i=0;i<2;++i) {
        *MC02_Wheels[i].GetData(0)=motor_measure_t();
        if(Motor_Devices.Register(&MC02_Wheels[i],(uint16_t)(0x201+i))!=MOTOR_REGISTER_OK)
            Error_Handler();
    }
    for(unsigned i=0;i<4;++i) {
        *MC02_Hips[i].GetData()=DM_Motor_measure_t();
        if(Motor_Devices.Register(&MC02_Hips[i],(uint16_t)(0x11+i))!=MOTOR_REGISTER_OK)
            Error_Handler();
    }
    
}
