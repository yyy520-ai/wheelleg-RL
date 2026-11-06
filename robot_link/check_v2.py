"""Short bring-up check: firmware vectors, cache invalidation, TCP/UART event ACKs."""
import argparse
import json
from pathlib import Path
import socket
import struct
import time

from .protocol_v2 import *
from .upper_v2 import Monitor
from .transport import Channel, precise_waits


def status(mode_epoch,zero_epoch,event,events,mode=0,reference=0):
    return STATUS.pack(mode_epoch,zero_epoch,event,events,mode,1,int(mode==2),0,
                       4 if reference else 0,15,15,reference,reference,0,0,1,0)


def joint(epoch):
    return JOINT.pack(epoch,15,15,0,0,.1,-.2,.3,-.4,1,2,3,4,0,0,0,0,0,0,0,0)


def local_check():
    path=Path(__file__).with_name('v2-firmware-vectors.json')
    vectors=json.loads(path.read_text(encoding='utf-8'))['vectors']
    for vector in vectors.values():
        raw=bytes.fromhex(vector['frame_hex']);p=Parser();decoded=[]
        for b in raw:decoded+=p.feed(bytes([b]))
        assert len(decoded)==1 and decoded[0].encode()==raw
        (decode_joint if decoded[0].kind==JOINT_STATE else decode_status)(decoded[0].payload)
    raw=bytes.fromhex(vectors['joint_referenced']['frame_hex'])
    bad=bytearray(raw);bad[-1]^=1
    assert len(Parser().feed(b'noise'+bad+raw))==1
    from .protocol import Frame as V1Frame
    assert Parser().feed(V1Frame(JOINT_STATE,1,1,0,joint(1)).encode())==[]
    m=Monitor([1,-1,1,-1])
    assert m.receive(Frame(JOINT_STATE,1,1,0,joint(1)),0)==[] and m.session is None
    m.receive(Frame(HELLO,1,1,0,hello(1)),0)
    ack=m.receive(Frame(CONTROL_STATUS,1,2,0,status(1,1,1,2,2,15)),0)
    assert ack[0].kind==EVENT_ACK and struct.unpack('<I',ack[0].payload)[0]==1
    m.receive(Frame(JOINT_STATE,1,3,0,joint(1)),0)
    q=m.snapshot(.001)['q_model_rad']
    assert abs(q[0]-Q_REF[0]-.1)<1e-6  # No second reduction by 19.20321.
    assert m.snapshot(.06)['q_model_rad'] is None
    m.receive(Frame(CONTROL_STATUS,1,4,0,status(2,2,2,8,1,0)),.01)
    assert m.joint is None
    m.receive(Frame(JOINT_STATE,1,5,0,joint(1)),.02)
    assert m.joint is None
    m.receive(Frame(HELLO,2,1,0,hello(1)),.03)
    assert m.status is None and m.joint is None
    assert newer(0,0xffffffff) and not newer(5,5)
    print('LOCAL_CHECK_OK: C vectors, fragmented/corrupt/v1 frames, conversion, stale/epoch/session gates',flush=True)


def link_check(host,port,serial_port=None,baud=921600):
    parser=Parser();session=time.monotonic_ns() & 0xffffffff or 1;seq=0;acks=[];ack_ms=[]
    channel=(Channel.uart(serial_port,baud) if serial_port else
             Channel(sock=socket.create_connection((host,port),timeout=3)))
    try:
        def send(kind,payload):
            nonlocal seq
            seq+=1
            channel.send(Frame(kind,session,seq,time.monotonic_ns()//1000,payload).encode())
        def expect(kind,event=None):
            started=time.monotonic();deadline=started+2
            while time.monotonic()<deadline:
                data=channel.receive(.01)
                for frame in parser.feed(data):
                    assert frame.kind in (HELLO_ACK,EVENT_ACK),'Unexpected output message'
                    assert frame.session==session
                    if frame.kind==kind:
                        if kind==HELLO_ACK:check_hello(frame.payload,2)
                        else:
                            assert struct.unpack('<I',frame.payload)[0]==event
                            acks.append(event)
                            ack_ms.append((time.monotonic()-started)*1000)
                        return
            raise TimeoutError('No expected ACK')
        send(HELLO,hello(1));expect(HELLO_ACK)
        scenarios=[(0,0,1,1,0,0),(1,1,2,8,1,0),(2,1,3,1<<10,0,15),
                   (3,1,4,2,2,15),(4,1,5,4,0,15)]
        for me,ze,event,events,mode,ref in scenarios:
            send(CONTROL_STATUS,status(me,ze,event,events,mode,ref));expect(EVENT_ACK,event)
            for _ in range(40):
                if ref:send(JOINT_STATE,joint(ze))
                time.sleep(.01)
        # Peer must never produce COMMAND during monitor-only bring-up.
        deadline=time.monotonic()+.1
        while time.monotonic()<deadline:
            assert all(f.kind in (HELLO_ACK,EVENT_ACK) for f in parser.feed(channel.receive(.01)))
    finally:
        channel.close()
    return {'passed':None,'ack_check_passed':True,'receiver_verification':'pending',
            'transport':'UART' if serial_port else 'TCP',
            'host':host,'port':port if not serial_port else None,'serial':serial_port,
            'baud':baud if serial_port else None,'session':session,'events_acked':acks,
            'event_ack_wait_ms':ack_ms,'joint_frames_sent':120,'parser':parser.stats,
            'simulated_lower':True,'motor_commands_sent':False,
            'scope':'Short physical UART bring-up with simulated MCU; not actual MCU or closed-loop control'
                    if serial_port else 'Short TCP bring-up; not actual MCU/UART or closed-loop control'}


def main():
    p=argparse.ArgumentParser();p.add_argument('--host');p.add_argument('--port',type=int,default=8766)
    p.add_argument('--serial');p.add_argument('--baud',type=int,default=921600)
    p.add_argument('--receiver-log',type=Path,help='Finalize existing report from the receiver JSONL log')
    p.add_argument('--report',type=Path);args=p.parse_args()
    if args.receiver_log:
        if not args.report:p.error('--receiver-log requires --report')
        report=json.loads(args.report.read_text(encoding='utf-8'))
        rows=[json.loads(line) for line in args.receiver_log.read_text(encoding='utf-8').splitlines() if line.strip()]
        snapshots=[r for r in rows if r['kind']=='snapshot' and r.get('session')==report['session']]
        if not snapshots:raise ValueError('Receiver log does not contain this session')
        end=rows[-1]
        if end['kind']!='end':raise ValueError('Receiver log is incomplete')
        if next(r for r in reversed(rows) if r['kind']=='snapshot')['session']!=report['session']:
            raise ValueError('Receiver log ends with another session')
        report['receiver_end']=end
        report['receiver_verification']='complete'
        report['passed']=(report.get('ack_check_passed',report.get('passed')) is True
                          and end['counts']['joint']==report['joint_frames_sent']
                          and end['counts']['status']==5 and end['counts']['acks']==5
                          and end['counts']['rejected']==end['counts']['invalid']==0
                          and all(end['parser'][k]==0 for k in ('bad_header','bad_crc','partial_timeout','discarded_bytes')))
        args.report.write_text(json.dumps(report,indent=2),encoding='utf-8')
        print(json.dumps(report),flush=True)
        return
    if args.host and args.serial:p.error('Choose --host or --serial')
    local_check()
    if args.host or args.serial:
        with precise_waits():report=link_check(args.host,args.port,args.serial,args.baud)
        print(json.dumps(report),flush=True)
        if args.report:
            args.report.parent.mkdir(parents=True,exist_ok=True)
            args.report.write_text(json.dumps(report,indent=2),encoding='utf-8')


if __name__=='__main__':main()
