#include "mc02_lower_link.h"
#include "mc02_joint_state.h"
#include "mc02_remote.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

typedef char float_must_be_32_bits[sizeof(float)==4 ? 1 : -1];
static void u16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void u32(uint8_t *p,uint32_t v) { unsigned i; for(i=0;i<4;++i) p[i]=(uint8_t)(v>>(8*i)); }
static void u64(uint8_t *p,uint64_t v) { unsigned i; for(i=0;i<8;++i) p[i]=(uint8_t)(v>>(8*i)); }
static void f32(uint8_t *p,float v) { uint32_t bits; memcpy(&bits,&v,4); u32(p,bits); }
static uint16_t crc16(const uint8_t *p,uint16_t length)
{
    uint16_t crc=0xffff; unsigned i;
    while(length--) {
        crc^=(uint16_t)*p++<<8;
        for(i=0;i<8;++i) crc=(uint16_t)((crc&0x8000) ? ((crc<<1)^0x1021) : (crc<<1));
    }
    return crc;
}
uint16_t MC02_Link_BuildFrame(uint8_t type,uint32_t session,uint32_t sequence,
                            uint64_t timestamp_us,uint32_t now_ms,uint8_t *out,uint16_t capacity)
{
    MC02_JointState joints; MC02_RemoteState remote;
    uint16_t n,total; uint8_t *p; unsigned i;
    if(type==MC02_LINK_JOINT_STATE) n=MC02_LINK_JOINT_PAYLOAD_SIZE;
    else if(type==MC02_LINK_CONTROL_STATUS) n=MC02_LINK_CONTROL_PAYLOAD_SIZE;
    else return 0;
    total=(uint16_t)(26+n);
    if(!out || !session || capacity<total) return 0;
    taskENTER_CRITICAL();
    MC02_Joints_Tick(now_ms); MC02_Joints_GetSnapshot(&joints); remote=MC02_Remote;
    taskEXIT_CRITICAL();
    memset(out,0,total); out[0]=0x57; out[1]=0x4c; out[2]=MC02_LINK_VERSION; out[3]=type;
    u16(out+4,n); u32(out+6,session); u32(out+10,sequence); u64(out+14,timestamp_us);
    u16(out+22,crc16(out,22)); p=out+24;
    if(type==MC02_LINK_JOINT_STATE) {
        u32(p,joints.zero_epoch); p[4]=joints.tracking_mask; p[5]=joints.reference_mask; p[6]=joints.fault_mask;
        for(i=0;i<4;++i) {
            int32_t age=(int32_t)(now_ms-joints.hip[i].last_rx_ms);
            f32(p+8+4*i,joints.hip[i].output_rad);
            /* Feedback may have arrived after the caller captured now_ms. */
            u32(p+24+4*i,joints.hip[i].seen ? (age>0 ? (uint32_t)age : 0) : UINT32_MAX);
            p[40+i]=joints.hip[i].fault;
        }
        p[44]=joints.zero_wait_mask;
    } else {
        u32(p,remote.mode_epoch); u32(p+4,joints.zero_epoch);
        u32(p+8,remote.event_id); u32(p+12,remote.pending_events);
        p[16]=remote.mode; p[17]=remote.online; p[18]=remote.rl_requested; p[19]=remote.output_enabled;
        p[20]=remote.zero_state; p[21]=remote.disable_sent_mask; p[22]=remote.zero_sent_mask;
        p[23]=joints.reference_mask; p[24]=joints.tracking_mask; p[25]=joints.fault_mask;
        p[26]=joints.zero_wait_mask; p[27]=remote.last_reason; u32(p+28,remote.tx_errors);
    }
    u16(out+24+n,crc16(out,(uint16_t)(24+n))); return total;
}
int MC02_Link_AckEvent(uint32_t event_id)
{
    int result;
    taskENTER_CRITICAL(); result=MC02_RemoteCore_AckEvents(event_id); taskEXIT_CRITICAL();
    return result;
}
