#include "mc02_link_engine.h"
#include "mc02_lower_link.h"
#include "mc02_remote.h"
#include "mc02_joint_state.h"
#include "mc02_full_state.h"
#include "mc02_command.h"
#include "mc02_link_test.h"
#include "mc02_control_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

volatile MC02_LinkCounters MC02_Link;
static uint8_t rx[282], tx[MC02_LINK_LENGTH_FRAME_SIZE], rx_seen, hello_sent, status_sent;
static uint16_t used;
static uint32_t partial_since, hello_at, status_at, joint_due, session_at;
static uint32_t sent_event, sent_mode, sent_zero, heartbeat_at, clock_last;
static uint64_t clock_ms;
static const uint8_t greeting[10]={1,1,2,0,100,0,0x33,0x33,0x33,0x40}; /* 2.8f */
/* Explicit upgrade ACK; legacy clients continue to echo interface 2 / 100 Hz. */
static const uint8_t full_ack[10]={2,1,3,0,50,0,0x33,0x33,0x33,0x40};
static const uint8_t fast_ack[10]={2,1,5,0,100,0,0x33,0x33,0x33,0x40};
static const uint8_t test_ack[10]={2,1,6,0,100,0,0x33,0x33,0x33,0x40};
static const uint8_t legs_ack[10]={2,1,7,0,100,0,0x33,0x33,0x33,0x40};
static const uint8_t length_ack[10]={2,1,9,0,100,0,0x33,0x33,0x33,0x40};
static const uint8_t torque_ack[10]={2,1,8,0,100,0,0x33,0x33,0x33,0x40};
#define COMMAND_TYPE 0x20U
static int command_type(uint8_t type) { return type==COMMAND_TYPE || type==MC02_LINK_LEGS_COMMAND || type==MC02_LINK_TORQUE_COMMAND; }
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0]|((uint16_t)p[1]<<8)); }
static uint32_t get32(const uint8_t *p)
{ return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static void put32(uint8_t *p,uint32_t v)
{ unsigned i; for(i=0;i<4;++i) p[i]=(uint8_t)(v>>(8*i)); }
static uint64_t get64(const uint8_t *p)
{ return (uint64_t)get32(p)|((uint64_t)get32(p+4)<<32); }
static void update_clock(uint32_t now)
{
    taskENTER_CRITICAL();
    clock_ms+=(uint32_t)(now-clock_last); clock_last=now;
    taskEXIT_CRITICAL();
}
uint64_t MC02_LinkEngine_NowUs(uint32_t now_ms)
{
    uint64_t current; int32_t elapsed;
    taskENTER_CRITICAL();
    current=clock_ms; elapsed=(int32_t)(now_ms-clock_last);
    taskEXIT_CRITICAL();
    return (current+(elapsed>0 ? (uint32_t)elapsed : 0U))*1000U;
}
static int test_profile(void) { return MC02_COMM_TEST_ONLY && MC02_Link.profile==6; }
static int full_profile(void) { return MC02_Link.profile==3 || MC02_Link.profile==5 || MC02_Link.profile==7 || MC02_Link.profile==8 || MC02_Link.profile==9 || test_profile(); }
static void invalidate(uint8_t reason)
{ MC02_Command_Invalidate(reason); MC02_LinkTest_Invalidate(); }
static uint16_t crc(const uint8_t *p,uint16_t n)
{
    uint16_t c=0xffff; unsigned i;
    while(n--) { c^=(uint16_t)*p++<<8;
        for(i=0;i<8;++i) c=(uint16_t)((c&0x8000)?((c<<1)^0x1021):(c<<1)); }
    return c;
}
void MC02_LinkEngine_ResetParser(void)
{ used=0; invalidate(MC02_COMMAND_REASON_UART_ERROR); }
static void new_session(uint32_t now)
{
    if(++MC02_Link.session==0) ++MC02_Link.session;
    MC02_Link.connected=0; MC02_Link.tx_sequence=0; MC02_Link.rx_sequence=0;
    MC02_Link.profile=0; MC02_Command_Init(MC02_Link.session);
    MC02_LinkTest_Init(MC02_Link.session);
    rx_seen=hello_sent=status_sent=0; session_at=now; used=0;
}
void MC02_LinkEngine_Init(uint32_t session,uint32_t now)
{
    memset((void *)&MC02_Link,0,sizeof(MC02_Link));
    MC02_Link.session=session?session:1;
    rx_seen=hello_sent=status_sent=0; used=0; session_at=now;
    taskENTER_CRITICAL(); clock_last=now; clock_ms=now; taskEXIT_CRITICAL();
    MC02_Command_Init(MC02_Link.session);
    MC02_LinkTest_Init(MC02_Link.session);
}
static void received(uint32_t now)
{
    uint8_t type=rx[3]; uint16_t n=get16(rx+4);
    uint32_t seq=get32(rx+10), event;
    if(get32(rx+6)!=MC02_Link.session) {
        if(command_type(type)) {
            if(MC02_Link.connected && test_profile())
                MC02_LinkTest_Reject(get32(rx+6),seq,get64(rx+14),rx+24,n,clock_ms*1000,MC02_COMMAND_REASON_SESSION);
            else invalidate(MC02_COMMAND_REASON_SESSION);
        }
        ++MC02_Link.rejected; return;
    }
    if(!MC02_Link.connected) {
        if(!hello_sent || type!=2 || n!=10 || rx[24]!=2 ||
           (memcmp(rx+25,greeting+1,9) && memcmp(rx+24,full_ack,10) && memcmp(rx+24,fast_ack,10) && memcmp(rx+24,legs_ack,10) && memcmp(rx+24,torque_ack,10) && memcmp(rx+24,length_ack,10) &&
            !(MC02_COMM_TEST_ONLY && !memcmp(rx+24,test_ack,10)))) {
            ++MC02_Link.rejected; return;
        }
        MC02_Link.profile=(uint8_t)get16(rx+26);
        MC02_Link.connected=1; status_sent=0; joint_due=now; heartbeat_at=now;
    } else {
        if(rx_seen && (int32_t)(seq-MC02_Link.rx_sequence)<=0) {
            if(command_type(type)) {
                if(test_profile()) MC02_LinkTest_Reject(get32(rx+6),seq,get64(rx+14),rx+24,n,
                                                       clock_ms*1000,MC02_COMMAND_REASON_REPLAY);
                else invalidate(MC02_COMMAND_REASON_REPLAY);
            }
            ++MC02_Link.rejected; return;
        }
        if(type==COMMAND_TYPE && test_profile()) {
            if(MC02_LinkTest_Receive(get32(rx+6),seq,get64(rx+14),rx+24,n,clock_ms*1000))
                ++MC02_Link.command_frames;
            else ++MC02_Link.rejected;
            /* A CRC-valid fresh test request proves transport liveness even
             * when its lease is deliberately expired in a latency experiment. */
        } else if(type==MC02_LINK_TORQUE_COMMAND && MC02_Link.profile==8) {
            if(!MC02_Command_ReceiveTorque(seq,rx+24,n,clock_ms*1000,now)) {
                ++MC02_Link.rejected; return;
            }
            ++MC02_Link.command_frames;
        } else if(type==MC02_LINK_LEGS_COMMAND && (MC02_Link.profile==7 || MC02_Link.profile==9)) {
            if(!MC02_Command_ReceiveLegs(seq,rx+24,n,clock_ms*1000,now)) {
                ++MC02_Link.rejected; return;
            }
            ++MC02_Link.command_frames;
        } else if(type==COMMAND_TYPE && full_profile() && MC02_Link.profile!=7 && MC02_Link.profile!=8 && MC02_Link.profile!=9) {
            if(!MC02_Command_Receive(seq,rx+24,n,clock_ms*1000,now)) {
                ++MC02_Link.rejected; return;
            }
            ++MC02_Link.command_frames;
        } else if(type==MC02_LINK_EVENT_ACK && n==4) {
            event=get32(rx+24);
            /* A valid reply to an advertised event proves liveness, even if a
             * newer event was raised meanwhile. It may not clear that new event. */
            if(!status_sent || !event || event!=sent_event) { ++MC02_Link.rejected; return; }
            if(MC02_Link_AckEvent(event)) ++MC02_Link.event_acks;
        } else {
            if(command_type(type)) invalidate(MC02_COMMAND_REASON_MODE);
            ++MC02_Link.rejected; return;
        }
    }
    MC02_Link.rx_sequence=seq; rx_seen=1; MC02_Link.last_ack_ms=now;
}
static void drop_one(uint32_t now)
{
    --used; memmove(rx,rx+1,used); partial_since=now;
}
static void parse(uint32_t now)
{
    uint16_t n,total;
    while(used) {
        if(rx[0]!=0x57 || (used>1 && rx[1]!=0x4c)) { drop_one(now); continue; }
        if(used<24) return;
        n=get16(rx+4);
        if(rx[2]!=2 || !get32(rx+6) || n>256 || get16(rx+22)!=crc(rx,22)) {
            invalidate(MC02_COMMAND_REASON_UART_ERROR);
            ++MC02_Link.bad_header; drop_one(now); continue;
        }
        total=(uint16_t)(26+n);
        if(used<total) return;
        if(get16(rx+total-2)!=crc(rx,(uint16_t)(total-2))) {
            invalidate(MC02_COMMAND_REASON_UART_ERROR);
            ++MC02_Link.bad_crc; drop_one(now); continue;
        }
        ++MC02_Link.rx_frames; received(now);
        used=(uint16_t)(used-total); memmove(rx,rx+total,used); partial_since=now;
    }
}
void MC02_LinkEngine_Input(uint8_t byte,uint32_t now)
{
    update_clock(now);
    if(used && (uint32_t)(now-partial_since)>=100) {
        invalidate(MC02_COMMAND_REASON_UART_ERROR);
        ++MC02_Link.partial_timeouts; drop_one(now); parse(now);
    }
    if(!used) partial_since=now;
    rx[used++]=byte; parse(now); /* parse always consumes a full 282-byte frame */
}
static uint16_t build_hello(void)
{
    unsigned i; uint16_t c; uint64_t stamp=clock_ms*1000;
    memset(tx,0,36); tx[0]=0x57; tx[1]=0x4c; tx[2]=2; tx[3]=1; tx[4]=10;
    put32(tx+6,MC02_Link.session); put32(tx+10,MC02_Link.tx_sequence);
    for(i=0;i<8;++i) tx[14+i]=(uint8_t)(stamp>>(8*i));
    c=crc(tx,22); tx[22]=(uint8_t)c; tx[23]=(uint8_t)(c>>8);
    memcpy(tx+24,greeting,10); c=crc(tx,34); tx[34]=(uint8_t)c; tx[35]=(uint8_t)(c>>8);
    return 36;
}
void MC02_LinkEngine_Poll(uint32_t now)
{
    MC02_RemoteState remote; uint32_t zero,period; uint16_t n; uint8_t type;
    update_clock(now);
    MC02_Command_Poll(clock_ms*1000,now);
    MC02_LinkTest_Poll(clock_ms*1000);
    if(used && (uint32_t)(now-partial_since)>=100) {
        invalidate(MC02_COMMAND_REASON_UART_ERROR);
        ++MC02_Link.partial_timeouts; drop_one(now); parse(now);
    }
    if((MC02_Link.connected && (uint32_t)(now-MC02_Link.last_ack_ms)>2500) ||
       (!MC02_Link.connected && hello_sent && (uint32_t)(now-session_at)>2500)) {
        ++MC02_Link.reconnects; new_session(now);
    }
    if(!MC02_Link.connected) {
        if(hello_sent && (uint32_t)(now-hello_at)<500) return;
        n=build_hello();
        if(MC02_LinkIO_Send(tx,n)) {
            ++MC02_Link.tx_frames; ++MC02_Link.hello_frames; ++MC02_Link.tx_sequence;
            hello_sent=1; hello_at=now;
        }
        return;
    }
    taskENTER_CRITICAL();
    if((uint32_t)(now-heartbeat_at)>=1000) {
        MC02_RemoteCore_RequestStatusAck(); heartbeat_at=now;
    }
    remote=MC02_Remote; zero=MC02_Joints.zero_epoch;
    taskEXIT_CRITICAL();
    type=MC02_Link.profile==9 ? MC02_LINK_LENGTH_STATE : MC02_Link.profile==8 ? MC02_LINK_TORQUE_STATE : MC02_Link.profile==7 ? MC02_LINK_LEGS_STATE :
        (full_profile() ? MC02_LINK_FULL_STATE : MC02_LINK_JOINT_STATE);
    period=MC02_Link.profile==3 ? 20U : 10U;
    if(!status_sent || remote.event_id!=sent_event || remote.mode_epoch!=sent_mode || zero!=sent_zero ||
       (uint32_t)(now-status_at)>=((MC02_Link.profile==2 && remote.pending_events)?20U:100U)) type=MC02_LINK_CONTROL_STATUS;
    else if((int32_t)(now-joint_due)<0) {
        if(test_profile() && MC02_LinkTest_HasPending()) type=MC02_LINK_COMMAND_REPORT;
        else return;
    }
    if(type==MC02_LINK_COMMAND_REPORT)
        n=MC02_LinkTest_BuildFrame(MC02_Link.session,MC02_Link.tx_sequence,clock_ms*1000,
                                  MC02_Link.bad_crc,MC02_Link.bad_header,tx,sizeof(tx));
    else if(type==MC02_LINK_LENGTH_STATE)
        n=MC02_LengthState_BuildFrame(MC02_Link.session,MC02_Link.tx_sequence,clock_ms*1000,now,tx,sizeof(tx));
    else if(type==MC02_LINK_TORQUE_STATE)
        n=MC02_TorqueState_BuildFrame(MC02_Link.session,MC02_Link.tx_sequence,clock_ms*1000,now,tx,sizeof(tx));
    else if(type==MC02_LINK_LEGS_STATE)
        n=MC02_LegsState_BuildFrame(MC02_Link.session,MC02_Link.tx_sequence,clock_ms*1000,now,tx,sizeof(tx));
    else if(type==MC02_LINK_FULL_STATE)
        n=MC02_FullState_BuildFrame(MC02_Link.session,MC02_Link.tx_sequence,clock_ms*1000,now,tx,sizeof(tx));
    else n=MC02_Link_BuildFrame(type,MC02_Link.session,MC02_Link.tx_sequence,clock_ms*1000,now,tx,sizeof(tx));
    if(!n) return;
    /* Zero may begin between the scheduling snapshot and frame construction. */
    if(type==MC02_LINK_JOINT_STATE && get32(tx+24)!=sent_zero) return;
    if((type==MC02_LINK_FULL_STATE || type==MC02_LINK_LEGS_STATE || type==MC02_LINK_TORQUE_STATE || type==MC02_LINK_LENGTH_STATE) && (get32(tx+24)!=sent_mode || get32(tx+28)!=sent_zero)) return;
    if(!MC02_LinkIO_Send(tx,n)) return;
    if(type==MC02_LINK_FULL_STATE || type==MC02_LINK_LEGS_STATE || type==MC02_LINK_TORQUE_STATE || type==MC02_LINK_LENGTH_STATE) {
        if(test_profile())
            MC02_LinkTest_RecordState(MC02_Link.tx_sequence,get64(tx+14),get32(tx+24),get32(tx+28),
                                      (uint8_t)((get16(tx+36)&2U)!=0));
        else MC02_Command_RecordState(MC02_Link.tx_sequence,get64(tx+14),get32(tx+24),get32(tx+28),
                                      (uint8_t)((get16(tx+36)&2U)!=0));
    }
    ++MC02_Link.tx_frames; ++MC02_Link.tx_sequence;
    if(type==MC02_LINK_COMMAND_REPORT) {
        MC02_LinkTest_Sent(); ++MC02_Link.report_frames;
    } else if(type==MC02_LINK_CONTROL_STATUS) {
        ++MC02_Link.status_frames; status_sent=1; status_at=now;
        sent_mode=get32(tx+24); sent_zero=get32(tx+28); sent_event=get32(tx+32);
    } else {
        if(type==MC02_LINK_FULL_STATE || type==MC02_LINK_LEGS_STATE || type==MC02_LINK_TORQUE_STATE || type==MC02_LINK_LENGTH_STATE) ++MC02_Link.full_frames;
        else ++MC02_Link.joint_frames;
        /* Preserve the selected schedule despite a preceding status frame;
         * skip missed periods rather than accumulating an unbounded queue. */
        do { joint_due+=period; } while((int32_t)(now-joint_due)>=0);
    }
}
