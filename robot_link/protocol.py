"""Transport-independent framing, state/command codecs and receiver checks."""
import binascii
from collections import OrderedDict
from dataclasses import dataclass
import math
import struct
import time

MAGIC = b"WL"
VERSION = 1
MAX_PAYLOAD = 256
HELLO, HELLO_ACK, STATE, COMMAND = 0x01, 0x02, 0x10, 0x20
STOP, TEST_ONLY = 0, 1  # No motor-enable mode is implemented.
OK, INVALID_STATE, POLICY_ERROR = 0, 1, 2
ROLE_LOWER, ROLE_UPPER = 1, 2
INTERFACE_ID = 1
TORQUE_LIMIT = 2.8
VALID_ALL = 7  # bit 0 IMU, bit 1 all hips, bit 2 both wheels
HEADER_BASE = struct.Struct("<2sBBHIIQ")  # 22 bytes; followed by header CRC16
HEADER_SIZE = HEADER_BASE.size + 2
HELLO_STRUCT = struct.Struct("<BBHHf")
STATE_STRUCT = struct.Struct("<II19f")
COMMAND_STRUCT = struct.Struct("<IQHBB2f")
STATE_FIELDS = (("quaternion_wxyz", 4), ("gyro_body_rad_s", 3),
                ("hip_position_rad", 4), ("hip_velocity_rad_s", 4),
                ("wheel_velocity_rad_s", 2), ("previous_wheel_torque_nm", 2))


def now_us():
    return time.perf_counter_ns() // 1000


def crc16(data):
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xffff, no reflection/xorout."""
    return binascii.crc_hqx(data, 0xFFFF)


def newer(seq, previous):
    return previous is None or 0 < ((seq - previous) & 0xFFFFFFFF) < 0x80000000


@dataclass(frozen=True)
class Frame:
    kind: int
    session: int
    sequence: int
    timestamp_us: int
    payload: bytes

    def encode(self):
        if not self.session or len(self.payload) > MAX_PAYLOAD:
            raise ValueError("Nonzero session and payload <=256 bytes required")
        header = HEADER_BASE.pack(MAGIC, VERSION, self.kind, len(self.payload),
                                  self.session, self.sequence, self.timestamp_us)
        header += struct.pack("<H", crc16(header))
        packet = header + self.payload
        return packet + struct.pack("<H", crc16(packet))


class Parser:
    """Incremental byte stream decoder; valid header CRC precedes trusting length."""
    def __init__(self, partial_timeout=0.1):
        self.buffer = bytearray()
        self.partial_timeout = partial_timeout
        self.waiting_since = None
        self.stats = dict(frames=0, header_errors=0, crc_errors=0, discarded_bytes=0,
                          partial_timeouts=0)

    def _drop(self, count):
        del self.buffer[:count]
        self.stats["discarded_bytes"] += count
        self.waiting_since = None

    def feed(self, data, *, at=None):
        at = time.perf_counter() if at is None else at
        self.buffer.extend(data)
        result = []
        while self.buffer:
            pos = self.buffer.find(MAGIC)
            if pos < 0:
                self._drop(len(self.buffer) - int(self.buffer[-1:] == MAGIC[:1]))
                break
            if pos:
                self._drop(pos)
            if len(self.buffer) < HEADER_SIZE:
                complete = False
            else:
                base = bytes(self.buffer[:HEADER_BASE.size])
                expected = struct.unpack_from("<H", self.buffer, HEADER_BASE.size)[0]
                _, version, kind, size, session, seq, stamp = HEADER_BASE.unpack(base)
                if crc16(base) != expected or version != VERSION or size > MAX_PAYLOAD or not session:
                    self.stats["header_errors"] += 1
                    self._drop(1)
                    continue
                length = HEADER_SIZE + size + 2
                complete = len(self.buffer) >= length
            if not complete:
                if self.waiting_since is None:
                    self.waiting_since = at
                elif at - self.waiting_since >= self.partial_timeout:
                    self.stats["partial_timeouts"] += 1
                    self._drop(1)
                    continue
                break
            raw = bytes(self.buffer[:length])
            if crc16(raw[:-2]) != struct.unpack_from("<H", raw, length - 2)[0]:
                self.stats["crc_errors"] += 1
                self._drop(1)
                continue
            result.append(Frame(kind, session, seq, stamp, raw[HEADER_SIZE:-2]))
            del self.buffer[:length]
            self.waiting_since = None
            self.stats["frames"] += 1
        return result


def hello(role):
    return HELLO_STRUCT.pack(role, TEST_ONLY, INTERFACE_ID, 100, TORQUE_LIMIT)


def check_hello(payload, role):
    if len(payload) != HELLO_STRUCT.size:
        raise ValueError("Wrong HELLO length")
    actual_role, mode, interface, hz, limit = HELLO_STRUCT.unpack(payload)
    if (actual_role, mode, interface, hz) != (role, TEST_ONLY, INTERFACE_ID, 100) or not math.isclose(limit, TORQUE_LIMIT, abs_tol=1e-6):
        raise ValueError("HELLO role/mode/interface/rate/torque mismatch")


def encode_state(state, validity=VALID_ALL):
    values = []
    for name, length in STATE_FIELDS:
        vector = state[name]
        if len(vector) != length or not all(math.isfinite(v) for v in vector):
            raise ValueError("Invalid " + name)
        values.extend(vector)
    return STATE_STRUCT.pack(validity, state["fault_flags"], *values)


def decode_state(frame):
    if len(frame.payload) != STATE_STRUCT.size:
        raise ValueError("Wrong STATE length")
    valid, faults, *values = STATE_STRUCT.unpack(frame.payload)
    if valid != VALID_ALL or faults or not all(math.isfinite(x) for x in values):
        raise ValueError("Invalid/missing sensor data or controller fault")
    state = {"schema": "mc02_state_v1", "sequence": frame.sequence,
             "sample_time_us": frame.timestamp_us, "imu_valid": True, "fault_flags": faults}
    for name, length in STATE_FIELDS:
        state[name], values = values[:length], values[length:]
    norm = math.sqrt(sum(x*x for x in state["quaternion_wxyz"]))
    if not 0.8 < norm < 1.2 or max(map(abs, state["previous_wheel_torque_nm"])) > TORQUE_LIMIT + 1e-6:
        raise ValueError("Invalid quaternion or previous accepted torque")
    return state


def command_payload(reference, torques=(0., 0.), *, mode=TEST_ONLY, reason=OK, lease_ms=30):
    if (not 1 <= lease_ms <= 30 or mode not in (STOP, TEST_ONLY)
            or not all(math.isfinite(t) and abs(t) <= TORQUE_LIMIT for t in torques)
            or len(torques) != 2 or (mode == STOP and any(torques))):
        raise ValueError("Invalid command limits/mode")
    return COMMAND_STRUCT.pack(reference.sequence, reference.timestamp_us, lease_ms, mode, reason, *torques)


class CommandGate:
    """Virtual lower-controller receiver. Never writes any hardware output."""
    def __init__(self, session):
        self.session = session
        self.sent = OrderedDict()
        self.last_sequence = None
        self.last_reference = None
        self.deadline_us = None
        self.torques = (0., 0.)
        self.locked = False
        self.expirations = 0

    def remember(self, state):
        self.sent[state.sequence] = state.timestamp_us
        if len(self.sent) > 512:
            self.sent.popitem(last=False)

    def expire(self, at_us):
        if self.deadline_us is not None and at_us > self.deadline_us:
            self.torques = (0., 0.)
            self.deadline_us = None
            self.locked = True
            self.expirations += 1
            return True
        return False

    def accept(self, frame, at_us):
        self.expire(at_us)
        if frame.kind != COMMAND or frame.session != self.session:
            return False, "session_or_type"
        if not newer(frame.sequence, self.last_sequence):
            return False, "duplicate_or_old_sequence"
        if len(frame.payload) != COMMAND_STRUCT.size:
            return False, "length"
        ref, stamp, lease, mode, reason, left, right = COMMAND_STRUCT.unpack(frame.payload)
        if mode not in (STOP, TEST_ONLY) or not all(math.isfinite(t) and abs(t) <= TORQUE_LIMIT + 1e-6 for t in (left, right)):
            return False, "mode_or_torque"
        if mode == STOP:
            if left or right:
                return False, "nonzero_stop"
            self.torques, self.locked, self.last_sequence = (0., 0.), True, frame.sequence
            self.deadline_us = None
            return False, "peer_stop_" + str(reason)
        if self.locked:
            return False, "fault_locked"
        if reason != OK or not 1 <= lease <= 30:
            return False, "reason_or_lease"
        if self.sent.get(ref) != stamp or not newer(ref, self.last_reference):
            return False, "unknown_or_old_state"
        if not 0 <= at_us - stamp <= lease * 1000:
            return False, "expired_state_reference"
        self.last_sequence, self.last_reference = frame.sequence, ref
        self.deadline_us = stamp + lease * 1000
        self.torques = (left, right)
        return True, "accepted"
