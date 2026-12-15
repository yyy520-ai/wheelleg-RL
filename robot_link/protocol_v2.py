"""WheelLeg Link v2 bring-up codecs, matching MC02_Link_BuildFrame."""
from dataclasses import dataclass
import math
import struct
import time

from .protocol import crc16, newer

VERSION = 2
HELLO, HELLO_ACK, JOINT_STATE, CONTROL_STATUS, EVENT_ACK = 1, 2, 0x11, 0x12, 0x13
HEADER = struct.Struct('<2sBBHIIQ')
GREETING = struct.Struct('<BBHHf')
JOINT = struct.Struct('<I4B4f4I8B')
STATUS = struct.Struct('<4I12BI')
EVENT_NAMES = ('BOOT','RL_ENTER','RL_EXIT','ZERO_BEGIN','ZERO_SENT','ZERO_FAILED',
               'ZERO_ABORTED','RC_LOST','RC_INVALID','ANGLE_STATUS','ZERO_REFERENCED','MODE_CHANGED')
Q_REF = (-1.401378575435,0.923092709642,-0.923092709642,1.401378575435)
PROFILE_HZ = {2:100,3:50,4:50,5:100,7:100,8:100,9:100}


@dataclass(frozen=True)
class Frame:
    kind: int
    session: int
    sequence: int
    timestamp_us: int
    payload: bytes

    def encode(self):
        if not 0 < self.session <= 0xffffffff or len(self.payload)>256:
            raise ValueError('Invalid session or payload size')
        h=HEADER.pack(b'WL',VERSION,self.kind,len(self.payload),self.session,self.sequence,self.timestamp_us)
        h+=struct.pack('<H',crc16(h))
        packet=h+self.payload
        return packet+struct.pack('<H',crc16(packet))


class Parser:
    def __init__(self):
        self.buffer=bytearray()
        self.waiting=None
        self.stats={'frames':0,'bad_header':0,'bad_crc':0,'partial_timeout':0,'discarded_bytes':0}

    def drop(self,n):
        del self.buffer[:n]
        self.stats['discarded_bytes']+=n
        self.waiting=None

    def feed(self,data,at=None):
        at=time.monotonic() if at is None else at
        self.buffer.extend(data)
        result=[]
        while self.buffer:
            p=self.buffer.find(b'WL')
            if p<0:
                self.drop(len(self.buffer)-int(self.buffer[-1:]==b'W'))
                break
            if p:self.drop(p)
            complete=False
            if len(self.buffer)>=24:
                _,version,kind,size,session,seq,stamp=HEADER.unpack_from(self.buffer)
                if version!=2 or not session or size>256 or crc16(self.buffer[:22])!=struct.unpack_from('<H',self.buffer,22)[0]:
                    self.stats['bad_header']+=1;self.drop(1);continue
                total=26+size
                complete=len(self.buffer)>=total
            if not complete:
                if self.waiting is None:self.waiting=at
                elif at-self.waiting>=.1:
                    self.stats['partial_timeout']+=1;self.drop(1);continue
                break
            packet=bytes(self.buffer[:total])
            if crc16(packet[:-2])!=struct.unpack_from('<H',packet,total-2)[0]:
                self.stats['bad_crc']+=1;self.drop(1);continue
            result.append(Frame(kind,session,seq,stamp,packet[24:-2]))
            del self.buffer[:total];self.waiting=None;self.stats['frames']+=1
        return result


def hello(role,profile=2):
    if profile not in PROFILE_HZ:raise ValueError('Unsupported profile')
    return GREETING.pack(role,1,profile,PROFILE_HZ[profile],2.8)


def check_hello(payload,role,profile=2):
    if len(payload)!=10:raise ValueError('HELLO length')
    r,mode,interface,hz,limit=GREETING.unpack(payload)
    if (r,mode,interface,hz)!=(role,1,profile,PROFILE_HZ[profile]) or not math.isclose(limit,2.8,abs_tol=1e-6):
        raise ValueError('HELLO contract mismatch')


def decode_joint(payload):
    if len(payload)!=48:raise ValueError('JOINT_STATE length')
    v=JOINT.unpack(payload)
    if v[4] or any(v[18:21]) or any(x>15 for x in (*v[1:4],v[17])):
        raise ValueError('JOINT_STATE reserved/masks')
    if not all(math.isfinite(x) for x in v[5:9]) or any(x>7 for x in v[13:17]):
        raise ValueError('JOINT_STATE numeric/fault values')
    return dict(zero_epoch=v[0],tracking_mask=v[1],reference_mask=v[2],fault_mask=v[3],
                output_position_rad=list(v[5:9]),sample_age_ms=list(v[9:13]),
                angle_fault=list(v[13:17]),zero_wait_mask=v[17])


def decode_status(payload):
    if len(payload)!=32:raise ValueError('CONTROL_STATUS length')
    names=('mode_epoch','zero_epoch','event_id','pending_events','mode','rc_online','rl_requested',
           'output_enabled','zero_state','disable_sent_mask','zero_sent_mask','reference_mask',
           'tracking_mask','fault_mask','zero_wait_mask','last_reason','tx_errors')
    s=dict(zip(names,STATUS.unpack(payload)))
    if (s['mode']>2 or any(s[n]>1 for n in ('rc_online','rl_requested','output_enabled'))
        or s['zero_state']>6 or s['last_reason']>7 or s['pending_events']&~0xfff
        or any(s[n]>15 for n in ('disable_sent_mask','zero_sent_mask','reference_mask','tracking_mask','fault_mask','zero_wait_mask'))
        or (s['pending_events'] and not s['event_id'])):
        raise ValueError('CONTROL_STATUS invalid fields')
    s['events']=[name for bit,name in enumerate(EVENT_NAMES) if s['pending_events']&(1<<bit)]
    return s
