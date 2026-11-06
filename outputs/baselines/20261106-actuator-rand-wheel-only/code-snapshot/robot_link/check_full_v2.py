"""Targeted codec/deadline checks and one short PC->Pi physical UART probe."""
import argparse
import json
from pathlib import Path
import time

from .protocol_v2 import Frame,Parser,HELLO,HELLO_ACK,CONTROL_STATUS,EVENT_ACK,STATUS,hello,check_hello
from .full_v2 import FULL,FULL_STATE,COMMAND,COMMAND_PAYLOAD,PROFILES,FullMonitor,decode_full,policy_state,timing_budget
from .transport import Channel,precise_waits


def fixture():
    vectors=json.loads(Path(__file__).with_name('v2-full-state-vectors.json').read_text(encoding='utf-8'))['vectors']
    return vectors


def status(event=1):
    return STATUS.pack(7,99,event,1<<9,2,1,1,1,4,15,15,15,15,0,0,7,0)


def full_payload():
    v=list(FULL.unpack(bytes.fromhex(fixture()['complete']['payload_hex'])))
    v[14:24]=[0]*10
    # Keep valid canonical pose values from C vectors; all source ages are fresh.
    return FULL.pack(*v)


def local_check():
    vectors=fixture()
    for v in vectors.values():
        raw=bytes.fromhex(v['frame_hex']);frames=Parser().feed(raw)
        assert len(frames)==1 and frames[0].encode()==raw
        decode_full(frames[0].payload)
    for profile in (3,4,5):
        m=FullMonitor(profile=profile,baud=230400 if profile==5 else 115200,mode='test')
        response=m.receive(Frame(HELLO,1,1,12345,hello(1)),0)
        check_hello(response[0].payload,2,profile)
        assert m.prepare(0) is None  # HELLO_ACK alone is not confirmation.
        m.receive(Frame(CONTROL_STATUS,1,2,12346,status()),0)
        raw=bytes.fromhex(vectors['complete']['payload_hex'])
        m.receive(Frame(FULL_STATE,1,123,95000,raw),0)
        s=policy_state(m.full,m.full_frame)
        assert abs(s['hip_position_rad'][0]+1.4)<1e-6  # No second q_ref/ratio.
        packet=m.prepare(.001)
        values=COMMAND_PAYLOAD.unpack(packet)
        assert values[:3]==(123,95000,60 if profile==4 else 30)
        assert values[3]==1 and values[-2:]==(7,99)
        assert m.prepare(.002) is None  # No reusing a snapshot to refresh expiry.
        m.receive(Frame(FULL_STATE,1,124,96000,raw),.003)
        assert m.prepare(.020) is None  # Known late even for profile 4 / TTL 60.
        assert m.last_gate==['known_late_reference']
        m.receive(Frame(FULL_STATE,1,125,97000,raw),.021)
        changed=bytearray(status());changed[0]=8
        m.receive(Frame(CONTROL_STATUS,1,126,98000,bytes(changed)),.022)
        assert m.full is None and m.prepare(.022) is None
    m=FullMonitor(mode='test')
    m.receive(Frame(HELLO,1,1,0,hello(1)),0)
    m.receive(Frame(CONTROL_STATUS,1,2,0,status()),0)
    m.receive(Frame(FULL_STATE,1,3,1,bytes.fromhex(vectors['nonfinite']['payload_hex'])),0)
    assert m.prepare(.001) is None
    m.mode='stop'
    assert COMMAND_PAYLOAD.unpack(m.prepare(.001))[2:7]==(0,0,0,0.,0.)
    assert abs(timing_budget()['nominal_uncovered_gap_wire_only_ms']-10.8333333333)<1e-6
    print('FULL_V2_OK: C vectors, canonical positions, profiles, source deadlines, latest-only, epochs, invalid flags, STOP',flush=True)


def uart_probe(port,baud,seconds,requested_profile=3):
    session=time.perf_counter_ns()&0xffffffff or 1
    channel=Channel.uart(port,baud);parser=Parser();sequence=0;references={};replies=[]
    profile=None;events=0;sent=0;tx_free=0.;next_status=0.;next_full=0.;writes=[]
    period=1/PROFILES[requested_profile]['hz'];payload=full_payload()
    def send(kind,payload):
        nonlocal sequence,tx_free
        stamp=time.perf_counter_ns()//1000;sequence+=1
        raw=Frame(kind,session,sequence,stamp,payload).encode()
        begin=time.perf_counter();channel.send(raw);finish=time.perf_counter()
        writes.append((finish-begin)*1000)
        # Windows WriteFile may already wait for the wire. Do not count it twice.
        tx_free=max(begin+len(raw)*10/baud,finish)
        return sequence,stamp
    try:
        with precise_waits():
            send(HELLO,hello(1));deadline=time.perf_counter()+3
            while profile is None and time.perf_counter()<deadline:
                for f in parser.feed(channel.receive(.001)):
                    if f.session==session and f.kind==HELLO_ACK:
                        check_hello(f.payload,2,requested_profile);profile=requested_profile
            if profile is None:raise TimeoutError('No requested-profile HELLO_ACK')
            start=time.perf_counter();end=start+seconds;next_status=start;next_full=start
            while time.perf_counter()<end+.15:
                now=time.perf_counter()
                # Simulate a single UART transmitter: do not pile frames into USB.
                if now<end and now>=tx_free:
                    if now>=next_status:
                        send(CONTROL_STATUS,status());next_status=now+.1
                    elif now>=next_full:
                        seq,stamp=send(FULL_STATE,payload);references[seq]=stamp;sent+=1
                        next_full+=period
                        if next_full<=now:next_full=now+period
                for frame in parser.feed(channel.receive(0)):
                    received=time.perf_counter_ns()//1000
                    assert frame.session==session
                    if frame.kind==EVENT_ACK:events+=1;continue
                    assert frame.kind==COMMAND,'Unexpected upper message'
                    ref,stamp,ttl,mode,reason,right,left,me,ze=COMMAND_PAYLOAD.unpack(frame.payload)
                    assert mode==1 and ttl==30 and (me,ze)==(7,99)
                    assert ref in references and references[ref]==stamp
                    age=(received-stamp)/1000
                    replies.append({'reference_sequence':ref,'source_age_at_pc_receive_ms':age,
                                    'legacy_30ms_would_accept':age<30,'arrival_us':received,
                                    'source_us':stamp,'ttl_ms':ttl,'torque_nm':[right,left]})
                time.sleep(.0005)
            ages=sorted(r['source_age_at_pc_receive_ms'] for r in replies)
            gaps=[]
            for a,b in zip(replies,replies[1:]):
                if a['legacy_30ms_would_accept'] and b['legacy_30ms_would_accept']:
                    gaps.append(max(0,(b['arrival_us']-a['source_us']-30000)/1000))
            return {'transport':'physical_UART','port':port,'baud':baud,'seconds':seconds,
                    'simulated_lower':True,'actual_MCU_tested':False,'motors_driven':False,
                    'profile':profile,'target_hz':PROFILES[profile]['hz'],
                    'full_states_sent':sent,'test_commands_received':len(replies),
                    'actual_full_state_rate_hz':sent/seconds,'max_write_call_ms':max(writes),
                    'status_acks':events,'parser':parser.stats,
                    'arrival_ms_min_median_max':([ages[0],ages[len(ages)//2],ages[-1]] if ages else None),
                    'legacy_30ms_accept_count':sum(r['legacy_30ms_would_accept'] for r in replies),
                    'legacy_nominal_coverage_gaps_ms':gaps,
                    'measurement_note':'Single PC clock from snapshot creation to command read; includes Windows USB receive delay. MCU arrival may be earlier. No cross-device clock subtraction.',
                    'replies':replies}
    finally:channel.close()


def main():
    p=argparse.ArgumentParser();p.add_argument('--serial');p.add_argument('--baud',type=int,default=115200)
    p.add_argument('--profile',type=int,choices=(3,5),default=3)
    p.add_argument('--seconds',type=float,default=2);p.add_argument('--report',type=Path)
    args=p.parse_args()
    if args.serial:
        report=uart_probe(args.serial,args.baud,args.seconds,args.profile)
        if args.report:
            args.report.parent.mkdir(parents=True,exist_ok=True)
            args.report.write_text(json.dumps(report,indent=2),encoding='utf-8')
        print(json.dumps({k:v for k,v in report.items() if k not in ('replies','legacy_nominal_coverage_gaps_ms')}),flush=True)
    else:local_check()


if __name__=='__main__':main()
