#include "mc02_remote.h"
#include "mc02_command.h"
#include "mc02_joint_state.h"
#include "mc02_wheel_torque.h"
#include "app_motor_config.h"
#include "protocol_dbus.h"
#include "dev_serial.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include <string.h>

typedef struct { uint32_t stamp; uint8_t bytes[18]; } DbusFrame;
static StaticQueue_t queue_control;
static uint8_t queue_storage[sizeof(DbusFrame)];
static QueueHandle_t dbus_queue;
static DbusFrame receiving;
static uint8_t byte_count, discard_to_idle;
static volatile uint32_t error_epoch;
static uint32_t consumed_error_epoch;
volatile MC02_DbusCounters MC02_Dbus;
static FDCAN_HandleTypeDef *pending_can;
static uint32_t pending_mask;

void MC02_Remote_Init(void)
{
    dbus_queue=xQueueCreateStatic(1,sizeof(DbusFrame),queue_storage,&queue_control);
    if(!dbus_queue) Error_Handler();
    MC02_RemoteCore_Init();
}
void MC02_Dbus_ByteFromISR(uint8_t byte)
{
    ++MC02_Dbus.bytes;
    if(discard_to_idle) return;
    if(byte_count<18) receiving.bytes[byte_count]=byte;
    if(byte_count<19) ++byte_count; /* Saturate: overlong frames cannot wrap to 18. */
}
void MC02_Dbus_IdleFromISR(void)
{
    BaseType_t wake=pdFALSE;
    if(!discard_to_idle && byte_count==18) {
        receiving.stamp=HAL_GetTick(); ++MC02_Dbus.frames;
        if(dbus_queue) xQueueOverwriteFromISR(dbus_queue,&receiving,&wake);
    } else if(byte_count || discard_to_idle) {
        ++MC02_Dbus.bad_lengths; ++error_epoch;
    }
    byte_count=discard_to_idle=0;
    portYIELD_FROM_ISR(wake);
}
void MC02_Dbus_ErrorFromISR(void)
{
    byte_count=0; discard_to_idle=1; ++error_epoch; ++MC02_Dbus.uart_errors;
}
void MC02_Remote_Poll(void)
{
    DbusFrame frame; RC_ctrl_t decoded={0}; int16_t channels[5];
    MC02_JointState joints;
    uint32_t now=HAL_GetTick();
    taskENTER_CRITICAL();
    if(consumed_error_epoch!=error_epoch) {
        consumed_error_epoch=error_epoch; MC02_RemoteCore_Invalid();
    }
    if(xQueueReceive(dbus_queue,&frame,0)==pdPASS) {
        now=HAL_GetTick(); /* A UART ISR may have preempted the initial tick read. */
        if((uint32_t)(now-frame.stamp)>MC02_RC_TIMEOUT_MS) MC02_RemoteCore_Invalid();
        else {
            sbus_to_rc(frame.bytes,&decoded);
            for(int i=0;i<5;++i) channels[i]=decoded.rc.ch[i];
            /* Confirmed with the user holding the transmitter normally:
             * physical left is raw s[1] (byte 5 bits 6..7), right is s[0].
             * Keep RemoteCore's physical left/right ZERO/RL semantics. */
            MC02_RemoteCore_Input((uint8_t)decoded.rc.s[1],(uint8_t)decoded.rc.s[0],channels,frame.stamp);
            /* Preserve the framework's existing remote view, but only the
             * private DBUS stream above is authoritative for the mode gate. */
            if(MC02_Remote.online) {
                taskENTER_CRITICAL(); RC_ctrl=decoded; taskEXIT_CRITICAL();
            }
        }
    }
    /* Only the chassis owner changes mode/CAN state. STOP delivery and mode
     * change are atomic with respect to the communication-task mailbox. */
    if(MC02_Command_TakeStopRequest()) MC02_RemoteCore_StopRun(MC02_REASON_UPPER_STOP);
    MC02_RemoteCore_Step(HAL_GetTick());
    MC02_Joints_Tick(HAL_GetTick()); MC02_Joints_GetSnapshot(&joints);
    MC02_RemoteCore_AnglesChanged(joints.tracking_mask,joints.reference_mask,joints.fault_mask,joints.zero_wait_mask);
    taskEXIT_CRITICAL();
}
void MC02_Remote_OnZeroBegin(void) { MC02_Joints_ZeroBegin(); }
void MC02_Remote_OnZeroTransmitted(uint8_t index) { MC02_Joints_ZeroTransmitted(index,HAL_GetTick()); }
void MC02_Remote_OnZeroAbort(void) { MC02_Joints_ZeroAbort(); }
int MC02_RemoteIO_Send(uint8_t index,uint8_t command)
{
    CANctrl *bus; FDCAN_HandleTypeDef *can;
    MC02_WheelTorqueResult wheel_result;
    if(index>5 || (command!=0xfd && command!=0xfe) || (index>=4 && command==0xfe)) return 0;
    can=index<4 ? MC02_Hips[index].CANx : (index==4 ? &hfdcan2 : &hfdcan1);
    bus=can==&hfdcan1 ? &CAN1_Ctrl : &CAN2_Ctrl;
    /* Capture this exact request before another task can submit a CAN frame. */
    taskENTER_CRITICAL();
    if(index>=4) {
        if(!MC02_WheelTorque_Submit((uint8_t)(index-4),0,&wheel_result)) {
            pending_can=0; pending_mask=0; taskEXIT_CRITICAL(); return 0;
        }
    }
    else if(command==0xfe) CAN_Cmd.DM_Motor_SetZeroT(&MC02_Hips[index]);
    else CAN_Cmd.DM_Motor_UnEnable(&MC02_Hips[index]);
    pending_mask=bus->LastTxBuffer;
    pending_can=bus->LastTxStatus==HAL_OK ? can : 0;
    taskEXIT_CRITICAL();
    return pending_can!=0;
}
int MC02_RemoteIO_Status(void)
{
    int status;
    if(!pending_can || !pending_mask) {
        pending_can=0; pending_mask=0; return -1;
    }
    if(HAL_FDCAN_IsTxBufferMessagePending(pending_can,pending_mask)) return 0;
    /* A FIFO slot becoming free also happens on failed/cancelled transmission.
     * TXBTO specifically records successful CAN transmission (bus ACK). */
    status=(pending_can->Instance->TXBTO & pending_mask) ? 1 : -1;
    /* A terminal result releases our handle: another owner can now reuse this
     * FIFO slot, and a later ownership handoff must not cancel its new frame. */
    pending_can=0; pending_mask=0;
    return status;
}
void MC02_RemoteIO_Cancel(void)
{
    if(pending_can && HAL_FDCAN_IsTxBufferMessagePending(pending_can,pending_mask))
        (void)HAL_FDCAN_AbortTxRequest(pending_can,pending_mask);
    pending_can=0; pending_mask=0;
}
