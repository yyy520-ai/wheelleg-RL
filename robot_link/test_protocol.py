"""Wire integrity, stream recovery, state contract and stale-command rejection tests."""
import math
import struct
import unittest

from .client import sample_state
from .protocol import *


def state_frame(seq=1, stamp=1000, session=123):
    return Frame(STATE, session, seq, stamp, encode_state(sample_state(0, (0, 0))))


class ProtocolTests(unittest.TestCase):
    def test_crc_reference(self):
        self.assertEqual(crc16(b"123456789"), 0x29B1)

    def test_state_size_and_round_trip(self):
        frame = state_frame()
        self.assertEqual(len(frame.encode()), 110)
        self.assertEqual(HEADER_SIZE, 24)
        self.assertEqual(len(command_payload(frame)), 24)
        decoded, = Parser().feed(frame.encode())
        state = decode_state(decoded)
        self.assertEqual(state["sequence"], 1)
        self.assertEqual(state["quaternion_wxyz"], [1, 0, 0, 0])
        self.assertAlmostEqual(state["gyro_body_rad_s"][1], math.radians(2)*2*math.pi*.2)

    def test_fragmentation_and_coalescing(self):
        raw = state_frame().encode() + state_frame(2).encode()
        parser, frames = Parser(), []
        for byte in b"garbageW" + raw:
            frames.extend(parser.feed(bytes([byte])))
        self.assertEqual([f.sequence for f in frames], [1, 2])
        self.assertEqual(len(Parser().feed(raw)), 2)

    def test_bad_header_and_packet_crc_recover(self):
        good = state_frame().encode()
        bad_header, bad_body = bytearray(good), bytearray(good)
        bad_header[4] ^= 1
        bad_body[-4] ^= 1
        parser = Parser()
        self.assertEqual(parser.feed(bytes(bad_header) + bytes(bad_body) + good), [state_frame()])
        self.assertGreaterEqual(parser.stats["header_errors"], 1)
        self.assertGreaterEqual(parser.stats["crc_errors"], 1)

    def test_oversized_length_not_trusted(self):
        base = HEADER_BASE.pack(MAGIC, 1, STATE, 300, 123, 2, 1000)
        raw = base + struct.pack("<H", crc16(base))
        self.assertEqual(Parser().feed(raw + state_frame().encode()), [state_frame()])

    def test_partial_frame_expires(self):
        parser = Parser()
        self.assertEqual(parser.feed(state_frame().encode()[:30], at=0), [])
        self.assertEqual(parser.feed(b"", at=.11), [])
        self.assertEqual(parser.stats["partial_timeouts"], 1)
        self.assertEqual(parser.feed(state_frame(3).encode(), at=.12), [state_frame(3)])

    def test_hello_contract(self):
        check_hello(hello(ROLE_LOWER), ROLE_LOWER)
        with self.assertRaises(ValueError):
            check_hello(hello(ROLE_UPPER), ROLE_LOWER)
        with self.assertRaises(ValueError):
            check_hello(HELLO_STRUCT.pack(1, 1, 1, 50, 2.8), 1)

    def test_sequence_wrap(self):
        self.assertTrue(newer(0, 0xFFFFFFFF))
        self.assertFalse(newer(3, 3))
        self.assertFalse(newer(3, 4))
        self.assertFalse(newer(0x80000000, 0))

    def test_missing_feedback_or_fault(self):
        sample = sample_state(0, (0, 0))
        with self.assertRaises(ValueError):
            decode_state(Frame(STATE, 123, 1, 1000, encode_state(sample, validity=3)))
        sample["fault_flags"] = 1
        with self.assertRaises(ValueError):
            decode_state(Frame(STATE, 123, 1, 1000, encode_state(sample)))

    def test_nan_and_quaternion_rejected(self):
        values = list(STATE_STRUCT.unpack(state_frame().payload))
        values[2] = float("nan")
        with self.assertRaises(ValueError):
            decode_state(Frame(STATE, 123, 1, 1000, STATE_STRUCT.pack(*values)))
        sample = sample_state(0, (0, 0))
        sample["quaternion_wxyz"] = [0]*4
        with self.assertRaises(ValueError):
            decode_state(Frame(STATE, 123, 1, 1000, encode_state(sample)))

    def gate(self):
        gate = CommandGate(123)
        state = state_frame()
        gate.remember(state)
        return gate, state

    def command(self, state, seq=10, **kwargs):
        return Frame(COMMAND, state.session, seq, 999999999, command_payload(state, (.1, -.1), **kwargs))

    def test_accepted_command_uses_local_state_clock(self):
        gate, state = self.gate()
        self.assertTrue(gate.accept(self.command(state), 2000)[0])
        self.assertAlmostEqual(gate.torques[0], .1)

    def test_expired_even_if_just_received(self):
        gate, state = self.gate()
        self.assertEqual(gate.accept(self.command(state), 31001), (False, "expired_state_reference"))
        self.assertEqual(gate.torques, (0, 0))

    def test_unknown_state_and_session(self):
        gate, state = self.gate()
        self.assertEqual(gate.accept(self.command(state_frame(2)), 2000)[1], "unknown_or_old_state")
        self.assertEqual(gate.accept(self.command(state_frame(session=124)), 2000)[1], "session_or_type")

    def test_replay_and_reordered_references(self):
        gate, state = self.gate()
        cmd = self.command(state)
        self.assertTrue(gate.accept(cmd, 2000)[0])
        self.assertEqual(gate.accept(cmd, 2100)[1], "duplicate_or_old_sequence")
        self.assertEqual(gate.accept(self.command(state, seq=11), 2200)[1], "unknown_or_old_state")

    def test_torque_and_lease_limits(self):
        gate, state = self.gate()
        for torque in (float("nan"), 2.9):
            payload = COMMAND_STRUCT.pack(1, 1000, 30, TEST_ONLY, OK, torque, 0)
            self.assertFalse(gate.accept(Frame(COMMAND, 123, 10, 0, payload), 2000)[0])
        with self.assertRaises(ValueError):
            command_payload(state, lease_ms=31)

    def test_lease_zeroes_and_latches(self):
        gate, state = self.gate()
        gate.accept(self.command(state), 2000)
        self.assertTrue(gate.expire(31001))
        self.assertEqual(gate.expirations, 1)
        self.assertFalse(gate.expire(31002))
        self.assertEqual(gate.expirations, 1)
        self.assertEqual(gate.torques, (0, 0))
        fresh = state_frame(2, stamp=32000)
        gate.remember(fresh)
        self.assertEqual(gate.accept(self.command(fresh, seq=11), 33000)[1], "fault_locked")

    def test_stop_latches(self):
        gate, state = self.gate()
        stop = Frame(COMMAND, 123, 10, 0, command_payload(state, mode=STOP, reason=INVALID_STATE))
        self.assertEqual(gate.accept(stop, 2000)[1], "peer_stop_1")
        self.assertTrue(gate.locked)
        with self.assertRaises(ValueError):
            command_payload(state, (.1, 0), mode=STOP)


if __name__ == "__main__":
    unittest.main()
