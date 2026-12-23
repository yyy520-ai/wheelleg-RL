#include "mc02_link_test.h"
#include "mc02_command.h"
#include "mc02_control_config.h"
#include <float.h>
#include <string.h>

typedef char test_float_is_32_bits[sizeof(float)==4 ? 1 : -1];
typedef struct {
    uint32_t sequence,mode_epoch,zero_epoch;
    uint64_t sample_us;
    uint8_t seen,valid;
} Reference;
typedef struct {
    uint32_t request_sequence,request_session,reference_sequence,source_age_us,remaining_us;
    uint64_t host_timestamp_us,reference_sample_us,receive_us;
    uint8_t mode,result,reason,flags;
} Receipt;
volatile MC02_LinkTestCounters MC02_LinkTest;
static Reference references[8],last_accepted;
static Receipt receipts[MC02_LINK_TEST_QUEUE_SIZE];
static unsigned next_reference,read_at,write_at;
static uint32_t current_mode,current_zero;
static uint8_t epoch_seen;
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0]|((uint16_t)p[1]<<8)); }
static uint32_t get32(const uint8_t *p)
{ return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static uint64_t get64(const uint8_t *p) { return (uint64_t)get32(p)|((uint64_t)get32(p+4)<<32); }
static float get_float(const uint8_t *p) { uint32_t bits=get32(p); float v; memcpy(&v,&bits,4); return v; }
static int finite_value(float v) { return v==v && v<=FLT_MAX && v>=-FLT_MAX; }
static uint32_t saturated_us(uint64_t v) { return v>UINT32_MAX ? UINT32_MAX : (uint32_t)v; }
static void put16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void put32(uint8_t *p,uint32_t v) { unsigned i; for(i=0;i<4;++i) p[i]=(uint8_t)(v>>(8*i)); }
static void put64(uint8_t *p,uint64_t v) { unsigned i; for(i=0;i<8;++i) p[i]=(uint8_t)(v>>(8*i)); }
static uint16_t crc16(const uint8_t *p,uint16_t n)
{
    uint16_t c=0xffff; unsigned i;
    while(n--) { c^=(uint16_t)*p++<<8;
        for(i=0;i<8;++i) c=(uint16_t)((c&0x8000) ? ((c<<1)^0x1021) : (c<<1)); }
    return c;
}
void MC02_LinkTest_Init(uint32_t session)
{
    memset((void *)&MC02_LinkTest,0,sizeof(MC02_LinkTest));
    memset(references,0,sizeof(references)); memset(&last_accepted,0,sizeof(last_accepted));
    memset(receipts,0,sizeof(receipts)); next_reference=read_at=write_at=0;
    current_mode=current_zero=0; epoch_seen=0; MC02_LinkTest.session=session;
}
void MC02_LinkTest_RecordState(uint32_t sequence,uint64_t sample_us,
    uint32_t mode_epoch,uint32_t zero_epoch,uint8_t observation_valid)
{
    Reference *r=&references[next_reference]; next_reference=(next_reference+1U)%8U;
    if(epoch_seen && (current_mode!=mode_epoch || current_zero!=zero_epoch)) {
        memset(&last_accepted,0,sizeof(last_accepted)); MC02_LinkTest.lease_active=0;
    }
    current_mode=mode_epoch; current_zero=zero_epoch; epoch_seen=1;
    r->sequence=sequence; r->sample_us=sample_us; r->mode_epoch=mode_epoch; r->zero_epoch=zero_epoch;
    r->seen=1; r->valid=(uint8_t)(observation_valid!=0);
}
void MC02_LinkTest_Poll(uint64_t now_us)
{
    if(MC02_LinkTest.lease_active && now_us>=MC02_LinkTest.expires_us) {
        MC02_LinkTest.lease_active=0; ++MC02_LinkTest.expired_count;
    }
}
void MC02_LinkTest_Invalidate(void) { MC02_LinkTest.lease_active=0; }
static const Reference *prepare_receipt(Receipt *r,uint32_t session,uint32_t sequence,
    uint64_t host_us,const uint8_t *p,uint16_t n,uint64_t now_us)
{
    unsigned i;
    memset(r,0,sizeof(*r)); r->request_session=session; r->request_sequence=sequence;
    r->host_timestamp_us=host_us; r->receive_us=now_us; r->source_age_us=UINT32_MAX;
    r->flags=MC02_COMM_TEST_ONLY ? 1U : 0U;
    r->mode=(p && n>=15) ? p[14] : 0xff;
    if(!p || n<12) return 0;
    r->reference_sequence=get32(p); r->reference_sample_us=get64(p+4);
    if(session!=MC02_LinkTest.session) return 0;
    for(i=0;i<8;++i) if(references[i].seen && references[i].sequence==r->reference_sequence &&
        references[i].sample_us==r->reference_sample_us) {
        if(references[i].valid) r->flags|=2;
        if(r->reference_sample_us<=now_us) r->source_age_us=saturated_us(now_us-r->reference_sample_us);
        return &references[i];
    }
    return 0;
}
static void enqueue(Receipt *r)
{
    if(MC02_LinkTest.lease_active) r->flags|=4;
    if(MC02_LinkTest.queued>=MC02_LINK_TEST_QUEUE_SIZE) { ++MC02_LinkTest.report_dropped; return; }
    receipts[write_at]=*r; write_at=(write_at+1U)%MC02_LINK_TEST_QUEUE_SIZE;
    ++MC02_LinkTest.queued;
}
static int rejected(Receipt *r,uint8_t reason)
{
    MC02_LinkTest.lease_active=0; ++MC02_LinkTest.rejected_count;
    r->result=MC02_TEST_REJECTED; r->reason=reason; enqueue(r); return 0;
}
void MC02_LinkTest_Reject(uint32_t request_session,uint32_t request_sequence,
    uint64_t host_timestamp_us,const uint8_t *payload,uint16_t length,
    uint64_t now_us,uint8_t reason)
{
    Receipt r;
    MC02_LinkTest_Poll(now_us);
    (void)prepare_receipt(&r,request_session,request_sequence,host_timestamp_us,payload,length,now_us);
    (void)rejected(&r,reason);
}
int MC02_LinkTest_Receive(uint32_t request_session,uint32_t request_sequence,
    uint64_t host_timestamp_us,const uint8_t *p,uint16_t n,uint64_t now_us)
{
    Receipt r; const Reference *ref; float a,b; uint16_t ttl;
    MC02_LinkTest_Poll(now_us);
    ref=prepare_receipt(&r,request_session,request_sequence,host_timestamp_us,p,n,now_us);
    if(request_session!=MC02_LinkTest.session) return rejected(&r,MC02_COMMAND_REASON_SESSION);
    if(!p || n!=MC02_COMMAND_PAYLOAD_SIZE) return rejected(&r,MC02_COMMAND_REASON_LENGTH);
    /* RUN is rejected even when its torque is zero: this is never an actuator interface. */
    if(r.mode==MC02_COMMAND_RUN) return rejected(&r,MC02_LINK_TEST_REASON_READ_ONLY);
    if(r.mode!=MC02_COMMAND_TEST_ONLY && r.mode!=MC02_COMMAND_STOP) return rejected(&r,MC02_COMMAND_REASON_MODE);
    a=get_float(p+16); b=get_float(p+20);
    if(!finite_value(a) || !finite_value(b) || a>2.8f || a<-2.8f || b>2.8f || b<-2.8f)
        return rejected(&r,MC02_COMMAND_REASON_TORQUE);
    if(r.mode==MC02_COMMAND_STOP) {
        if(a!=0 || b!=0) return rejected(&r,MC02_COMMAND_REASON_TORQUE);
        MC02_LinkTest.lease_active=0; ++MC02_LinkTest.accepted_count;
        r.result=MC02_TEST_STOPPED; enqueue(&r); return 1;
    }
    ttl=get16(p+12); if(ttl<1 || ttl>30) return rejected(&r,MC02_COMMAND_REASON_TTL);
    if(!ref) return rejected(&r,MC02_COMMAND_REASON_REFERENCE);
    if(get32(p+24)!=ref->mode_epoch || get32(p+28)!=ref->zero_epoch ||
       ref->mode_epoch!=current_mode || ref->zero_epoch!=current_zero)
        return rejected(&r,MC02_COMMAND_REASON_EPOCH);
    if(ref->sample_us>now_us || now_us-ref->sample_us>=(uint64_t)ttl*1000U)
        return rejected(&r,MC02_COMMAND_REASON_EXPIRED);
    if(last_accepted.seen && ((int32_t)(ref->sequence-last_accepted.sequence)<=0 ||
       ref->sample_us<=last_accepted.sample_us)) return rejected(&r,MC02_COMMAND_REASON_REFERENCE_ORDER);
    last_accepted=*ref;
    MC02_LinkTest.expires_us=ref->sample_us+(uint64_t)ttl*1000U;
    MC02_LinkTest.lease_active=1; ++MC02_LinkTest.accepted_count;
    r.result=MC02_TEST_ACCEPTED; r.remaining_us=saturated_us(MC02_LinkTest.expires_us-now_us);
    enqueue(&r); return 1;
}
int MC02_LinkTest_HasPending(void) { return MC02_LinkTest.queued!=0; }
uint16_t MC02_LinkTest_BuildFrame(uint32_t session,uint32_t sequence,uint64_t tx_time_us,
    uint32_t bad_crc,uint32_t bad_header,uint8_t *out,uint16_t capacity)
{
    const Receipt *r; uint8_t *p;
    if(!out || !session || session!=MC02_LinkTest.session || !MC02_LinkTest.queued ||
       capacity<MC02_LINK_REPORT_FRAME_SIZE) return 0;
    r=&receipts[read_at]; memset(out,0,MC02_LINK_REPORT_FRAME_SIZE);
    out[0]=0x57; out[1]=0x4c; out[2]=2; out[3]=MC02_LINK_COMMAND_REPORT;
    put16(out+4,MC02_LINK_REPORT_PAYLOAD_SIZE); put32(out+6,session); put32(out+10,sequence);
    put64(out+14,tx_time_us); put16(out+22,crc16(out,22)); p=out+24;
    put32(p,r->request_sequence); put32(p+4,r->request_session); put64(p+8,r->host_timestamp_us);
    put32(p+16,r->reference_sequence); put64(p+20,r->reference_sample_us); put64(p+28,r->receive_us);
    put32(p+36,r->source_age_us); put32(p+40,r->remaining_us);
    p[44]=r->mode; p[45]=r->result; p[46]=r->reason; p[47]=r->flags;
    /* These cumulative counters describe report construction, not decision time. */
    put32(p+48,MC02_LinkTest.accepted_count); put32(p+52,MC02_LinkTest.rejected_count);
    put32(p+56,MC02_LinkTest.report_dropped); put32(p+60,MC02_LinkTest.expired_count);
    put32(p+64,bad_crc); put32(p+68,bad_header);
    put16(out+96,crc16(out,96)); return MC02_LINK_REPORT_FRAME_SIZE;
}
void MC02_LinkTest_Sent(void)
{
    if(!MC02_LinkTest.queued) return;
    read_at=(read_at+1U)%MC02_LINK_TEST_QUEUE_SIZE; --MC02_LinkTest.queued;
    ++MC02_LinkTest.reports_sent;
}
