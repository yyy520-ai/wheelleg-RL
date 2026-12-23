#include "mc02_wheel_torque.h"
#include "mc02_remote.h"
#include "mc02_control_config.h"
#include "app_motor.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

volatile MC02_WheelTorqueCounters MC02_WheelTorque;

void MC02_WheelTorque_GetCounters(MC02_WheelTorqueCounters *out)
{
    if(!out) return;
    taskENTER_CRITICAL(); memcpy(out,(const void *)&MC02_WheelTorque,sizeof(*out)); taskEXIT_CRITICAL();
}
int MC02_WheelTorque_Submit(uint8_t wheel,float motor_output_nm,MC02_WheelTorqueResult *out)
{
    MC02_WheelTorqueFrame frame; uint32_t now; int valid,ok;
    CANctrl *bus; FDCAN_HandleTypeDef *can;
    if(!out) return 0;
    memset(out,0,sizeof(*out));
    if(wheel>MC02_WHEEL_LEFT) { out->request_status=MC02_WHEEL_REQUEST_INVALID; return 0; }
    valid=MC02_WheelTorque_Build(wheel,motor_output_nm,&frame);
    can=wheel==MC02_WHEEL_RIGHT ? &hfdcan2 : &hfdcan1;
    bus=wheel==MC02_WHEEL_RIGHT ? &CAN2_Ctrl : &CAN1_Ctrl;
    /* Serialize authorization, CAN queue insertion and capture of this request
     * mask with remote/stop processing and other users of LastTxStatus/Buffer. */
    taskENTER_CRITICAL();
    now=HAL_GetTick();
    if(!valid) {
        ++MC02_WheelTorque.invalid_requests; out->request_status=MC02_WHEEL_REQUEST_INVALID;
    } else if(motor_output_nm!=0 && (MC02_COMM_TEST_ONLY || !(MC02_Remote.wheel_output_enabled && MC02_Remote.online &&
              MC02_Remote.mode==MC02_MODE_RL && MC02_Remote.rl_requested &&
              (uint32_t)(now-MC02_Remote.last_rx_ms)<=MC02_RC_TIMEOUT_MS))) {
        ++MC02_WheelTorque.blocked_requests; out->request_status=MC02_WHEEL_REQUEST_BLOCKED;
    }
    if(out->request_status!=MC02_WHEEL_REQUEST_OK)
        (void)MC02_WheelTorque_Build(wheel,0,&frame);
    CAN_Cmd.SendData(can,MC02_WHEEL_COMMAND_ID,frame.data,8);
    ok=bus->LastTxStatus==HAL_OK;
    if(ok) {
        out->tx_buffer=bus->LastTxBuffer; out->current_code=frame.current_code;
        out->motor_output_nm=frame.motor_output_nm; out->limited=frame.limited;
        ++MC02_WheelTorque.submitted_frames;
        MC02_WheelTorque.submitted_mask|=(uint8_t)(1U<<wheel);
        MC02_WheelTorque.last_submit_ms[wheel]=now;
        MC02_WheelTorque.last_submitted_motor_nm[wheel]=frame.motor_output_nm;
        MC02_WheelTorque.last_submitted_current[wheel]=frame.current_code;
    } else ++MC02_WheelTorque.tx_errors;
    taskEXIT_CRITICAL();
    return ok;
}
