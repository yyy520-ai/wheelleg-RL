"""Deterministic, in-memory checks for the resident ground controller.

Run with ``python -m robot_link.check_ground``. No UART, socket, Pi, firmware,
or actuator is opened. The peer below models only the existing wire contract.
"""
from collections import deque
from contextlib import ExitStack, nullcontext
from copy import deepcopy
import math
import time
from unittest.mock import patch

import numpy as np

from .check_full_v2 import fixture
from .check_run_v2 import FakeRuntime, payload as run_payload
from .full_v2 import COMMAND, COMMAND_PAYLOAD, FULL, FULL_STATE, decode_full
from .protocol_v2 import (CONTROL_STATUS, HELLO, HELLO_ACK, STATUS,
                          Frame, Parser, hello)


def status_payload(epoch=6, zero=99, *, mode=0, event=1, reason=1,
                   hip=False, fault=0, pending=1 << 11):
    return STATUS.pack(epoch, zero, event, pending, mode, 1, int(mode == 2),
                       int(hip), 4, 15, 15, 15, 15, fault, 0, reason, 0)


def standing_payload(epoch=6, zero=99, *, mode=0, hip=False, wheel=False,
                     flags=None, q=0., qd=0., roll=0., velocity=(0., 0.), dm_fault=0):
    values = list(FULL.unpack(run_payload(mode_epoch=epoch, zero_epoch=zero)))
    values[3] = (0x13 | (0x20 if mode == 2 else 0) |
                 (4 if hip else 0) | (8 if wheel else 0)) if flags is None else flags
    values[24:28] = [math.cos(roll / 2), math.sin(roll / 2), 0., 0.]
    values[28:31] = [roll, 0., 0.]
    values[31:34] = [0., 0., 0.]
    values[37:40] = [0., math.sin(roll), -math.cos(roll)]
    values[40:44] = [q] * 4
    values[44:48] = [qd] * 4
    values[48:50] = velocity
    values[50:52] = [0., 0.]
    values[10] = dm_fault
    return FULL.pack(*values)


class Clock:
    def __init__(self):
        self.now = 10.

    def seconds(self):
        return self.now

    def nanoseconds(self):
        return round(self.now * 1_000_000_000)

    def sleep(self, seconds):
        self.now += max(0., seconds)


class Runtime(FakeRuntime):
    """A trained-policy stand-in with outputs above the diagnostic torque cap."""
    def infer(self, obs):
        super().infer(obs)
        return (np.array([[.8, -.7]], dtype=np.float32),
                np.array([2.24, -1.96], dtype=np.float32))


class Peer:
    def __init__(self, clock, *, initial_rl=False, two_cycles=False,
                 fault=None, partial_write=False, stance=None, cruise=False,
                 leg_delay=0., off_outputs_lag=False, off_fault=False):
        self.clock, self.started = clock, clock.now
        self.session, self.sequence, self.stamp = 1, 0, 90_000_000
        self.epoch, self.zero, self.event = (7 if initial_rl else 6), 99, 0
        self.mode, self.hip = (2 if initial_rl else 0), initial_rl
        self.reason = 1
        self.last_run_epoch = None
        self.incoming = deque()
        self.commands, self.sent_frames = [], []
        self.last_host_sequences = {}
        self.references, self.last_references = {}, {}
        self.handshaken = False
        self.closed = False
        self.next_full = self.next_status = float('inf')
        self.fault, self.fault_injected = fault, False
        self.drop_data = False
        self.partial_write, self.partial_failed = partial_write, False
        self.stance = stance or {}
        self.cruise = cruise
        self.leg_delay, self.hip_ready_at = leg_delay, None
        self.off_outputs_lag, self.off_fault = off_outputs_lag, off_fault
        self.timeline = deque([] if initial_rl else [(0.04, 2)])
        if two_cycles:
            self.timeline.extend([(0.26, 0), (0.38, 2)])
        self.incoming.append(self.frame(HELLO, hello(1)))

    @property
    def elapsed(self):
        return self.clock.now - self.started

    def frame(self, kind, value):
        self.sequence += 1
        self.stamp = max(self.stamp + 1000, round((90 + self.elapsed) * 1_000_000))
        if kind == FULL_STATE:
            self.references[self.session, self.sequence] = (self.stamp, decode_full(value))
        return Frame(kind, self.session, self.sequence, self.stamp, value).encode()

    def status(self):
        self.event += 1
        return self.frame(CONTROL_STATUS,
                          status_payload(self.epoch, self.zero, mode=self.mode,
                                         event=self.event, reason=self.reason, hip=self.hip))

    def full(self, **overrides):
        fields = dict(mode=self.mode, hip=self.hip,
                      wheel=self.mode == 2 and self.last_run_epoch == self.epoch)
        fields.update(self.stance(self.elapsed) if callable(self.stance) else self.stance)
        if self.cruise and self.last_run_epoch == self.epoch:
            fields['velocity'] = (3., -3.)
        fields.update(overrides)
        return self.frame(FULL_STATE, standing_payload(self.epoch, self.zero, **fields))

    def transition(self, mode):
        if self.mode != mode:
            self.epoch += 1
        self.mode, self.hip, self.reason = mode, mode == 2 and not self.leg_delay, 1
        if mode == 0 and self.off_outputs_lag:
            self.hip = True
        self.hip_ready_at = self.clock.now + self.leg_delay if mode == 2 else None
        self.last_run_epoch = None
        self.incoming.append(self.status() + self.full(dm_fault=int(mode == 0 and self.off_fault)))

    def inject_fault(self):
        self.fault_injected = True
        if self.fault == 'crc':
            damaged = bytearray(self.full())
            damaged[-1] ^= 1
            self.incoming.append(bytes(damaged) + self.full())
        elif self.fault == 'invalid_batch':
            self.incoming.append(self.full(flags=0x35) + self.full())
        elif self.fault == 'stall':
            self.drop_data = True
        elif self.fault == 'session':
            self.session += 1
            self.sequence = 0
            self.handshaken = False
            self.incoming.append(self.frame(HELLO, hello(1)))
        elif self.fault == 'zero':
            self.zero += 1
            self.incoming.append(self.status() + self.full())
        elif self.fault == 'tilt':
            self.incoming.append(self.full(roll=math.radians(25)) + self.full())
        elif self.fault == 'speed':
            self.incoming.append(self.full(velocity=(101., 0.)) + self.full())
        else:
            raise AssertionError(f'Unknown injected fault {self.fault}')

    def send(self, raw):
        frames = Parser().feed(raw)
        assert len(frames) == 1
        frame = frames[0]
        previous = self.last_host_sequences.get(frame.session)
        assert previous is None or frame.sequence > previous, 'Host sequence reused in a live session'
        self.last_host_sequences[frame.session] = frame.sequence
        self.sent_frames.append(frame)
        if frame.kind == HELLO_ACK:
            self.handshaken = True
            self.incoming.append(self.status() + self.full())
            self.next_full, self.next_status = self.clock.now + .01, self.clock.now + .1
        elif frame.kind == COMMAND:
            values = COMMAND_PAYLOAD.unpack(frame.payload)
            self.commands.append({'at': self.elapsed, 'frame': frame, 'values': values})
            if values[3] == 2:
                assert self.mode == 2, 'RUN sent while the peer is OFF'
                assert values[2] == 30 and values[-2:] == (self.epoch, self.zero)
                ref_stamp, ref_full = self.references[frame.session, values[0]]
                assert values[1] == ref_stamp
                assert values[-2:] == (ref_full['mode_epoch'], ref_full['zero_epoch'])
                identity = frame.session, values[-2], values[-1]
                previous_ref = self.last_references.get(identity)
                assert previous_ref is None or (values[0] > previous_ref[0] and
                                                values[1] > previous_ref[1])
                self.last_references[identity] = values[:2]
                assert all(math.isfinite(x) and abs(x) <= 2.8 for x in values[5:7])
                self.last_run_epoch = self.epoch
                if self.partial_write and not self.partial_failed:
                    self.partial_failed = True
                    raise OSError('simulated partial first RUN write')
                runs = sum(c['values'][3] == 2 for c in self.commands)
                if self.fault and runs == 2 and not self.fault_injected:
                    self.inject_fault()
            elif values[3] == 0:
                assert values[5:7] == (0., 0.)
                if self.mode != 0:
                    self.epoch += 1
                    self.reason = 7
                self.mode, self.hip, self.last_run_epoch = 0, False, None
                self.drop_data = False
                self.incoming.append(self.status() + self.full())

    def receive(self, timeout=0):
        if self.incoming:
            return self.incoming.popleft()
        self.clock.sleep(max(0., timeout))
        if self.handshaken and not self.drop_data:
            while self.timeline and self.elapsed >= self.timeline[0][0]:
                _, mode = self.timeline.popleft()
                self.transition(mode)
            if self.mode == 2 and self.hip_ready_at is not None and self.clock.now >= self.hip_ready_at:
                self.hip = True
            if self.clock.now >= self.next_status:
                self.incoming.append(self.status())
                self.next_status = self.clock.now + .1
            if self.clock.now >= self.next_full:
                self.incoming.append(self.full())
                self.next_full = self.clock.now + .01
        return self.incoming.popleft() if self.incoming else b''

    def close(self):
        self.closed = True


def execute(*, seconds=.24, check_only=False, shutdown_at=None,
            fail_log=False, runtime=None, **peer_options):
    from . import ground_runtime as ground
    clock = Clock()
    peer = Peer(clock, **peer_options)
    runtime = Runtime() if runtime is None else runtime
    records = []
    logging_failed = False

    def record(kind, value):
        nonlocal logging_failed
        trigger = ((fail_log is True and kind == 'command_sent' and value.get('mode') == 2)
                   or (fail_log == 'full_after_run' and kind == 'full_state'
                       and any(c['values'][3] == 2 for c in peer.commands)))
        if fail_log and (logging_failed or trigger):
            logging_failed = True
            raise OSError('simulated persistent log write failure')
        records.append((kind, deepcopy(value)))

    with ExitStack() as stack:
        for name, replacement in (('perf_counter', clock.seconds),
                                  ('perf_counter_ns', clock.nanoseconds),
                                  ('monotonic', clock.seconds),
                                  ('monotonic_ns', clock.nanoseconds),
                                  ('sleep', clock.sleep)):
            stack.enter_context(patch.object(time, name, replacement))
        if hasattr(ground, 'precise_waits'):
            stack.enter_context(patch.object(ground, 'precise_waits', nullcontext))
        stop_at = shutdown_at if shutdown_at is not None else seconds
        result = ground.serve_ground(
            peer, runtime, record,
            stop_requested=(None if check_only else lambda: peer.elapsed >= stop_at),
            check_only=check_only, seconds=seconds if check_only else 0,
            console=lambda text: None)
    assert peer.closed, 'Resident service did not release its channel'
    return peer, runtime, records, result


def commands(peer, mode):
    return [row for row in peer.commands if row['values'][3] == mode]


def assert_stop(peer, result):
    assert commands(peer, 0), result
    assert peer.commands[-1]['values'][3] == 0, result
    assert result['stop_result']['packet_written'], result
    assert result['stop_result']['outputs_disabled_observed'], result


def lifecycle_checks():
    peer, runtime, records, result = execute(seconds=.62, two_cycles=True, leg_delay=.03,
                                            off_outputs_lag=True)
    assert not result['fault'], result
    assert result['cycles'] == 2 and result['normal_cycles_completed'] == 1, result
    runs = commands(peer, 2)
    assert {x['values'][-2] for x in runs} == {7, 9}, result
    assert runs[0]['at'] >= .169, 'RUN began before hip enable + 100ms qualification'
    assert len(commands(peer, 0)) == 2, 'Normal OFF must send one STOP, then exit sends one'
    assert_stop(peer, result)
    assert sum(kind == 'cycle_started' for kind, _ in records) == 2
    assert runtime.calls >= len(runs)
    assert max(abs(x['values'][5]) for x in runs) > .8
    print('PASS two OFF/RL cycles, delayed hip startup, continuous qualification, live-session sequences and 30ms references')

    # The prior cycle's successful STOP must not suppress exit STOP for a new
    # episode whose local hip PD is active but whose first RUN has not happened.
    peer, _, _, result = execute(seconds=.42, two_cycles=True)
    assert result['cycles'] == 1 and len(commands(peer, 0)) == 2, result
    assert_stop(peer, result)

    peer, _, _, result = execute(seconds=.24, cruise=True)
    assert not result['fault'] and len(commands(peer, 2)) > 4, result
    assert_stop(peer, result)
    print('PASS second-episode pre-RUN exit STOP and formal RUN beyond probe torque/speed limits')


def startup_checks():
    from .ground_runtime import GroundMonitor

    # A source-TTL gap while accumulating the startup hold must revoke that
    # qualification, even though it is shorter than the 50ms general age gate.
    monitor = GroundMonitor(Runtime())
    monitor.receive(Frame(HELLO, 1, 1, 0, hello(1)), 0.)
    monitor.receive(Frame(CONTROL_STATUS, 1, 2, 1000, status_payload()), 0.)
    monitor.receive(Frame(FULL_STATE, 1, 3, 2000, standing_payload()), 0.)
    monitor.receive(Frame(CONTROL_STATUS, 1, 4, 10000,
                          status_payload(7, mode=2, hip=True, event=2)), .01)
    monitor.receive(Frame(FULL_STATE, 1, 5, 11000,
                          standing_payload(7, mode=2, hip=True)), .01)
    assert monitor.off_token is not None
    assert monitor.prepare(.036) is None and monitor.off_token is None
    for i in range(14):
        at = .05 + i * .01
        monitor.receive(Frame(FULL_STATE, 1, 6 + i, 50000 + i * 10000,
                              standing_payload(7, mode=2, hip=True)), at)
        assert monitor.prepare(at) is None
    assert monitor.runtime.calls == 0

    peer, runtime, _, result = execute(initial_rl=True)
    assert not commands(peer, 2) and runtime.calls == 0, result
    assert_stop(peer, result)  # Already-active independent hip PD still needs exit STOP.
    for stance in ({'q': .3}, {'qd': .8}, {'roll': math.radians(12)}, {'velocity': (1.5, 0.)}):
        peer, runtime, _, result = execute(stance=stance)
        assert not commands(peer, 2) and runtime.calls == 0, (stance, result)
        assert_stop(peer, result)
    peer, runtime, _, result = execute(shutdown_at=.09)
    assert not commands(peer, 2) and runtime.calls == 0, result
    assert_stop(peer, result)
    peer, runtime, _, result = execute(seconds=.02)
    assert not peer.commands and runtime.calls == 0 and result['stop_result'] is None, result
    peer, _, _, result = execute(seconds=.34,
                                stance=lambda elapsed: {'qd': .8} if .10 <= elapsed <= .16 else {})
    assert commands(peer, 2) and commands(peer, 2)[0]['at'] >= .269, result
    assert_stop(peer, result)
    print('PASS fresh OFF/RL, posture/velocity/tilt startup gates, pre-RUN signal STOP and idle no-STOP')


def fault_checks():
    for fault in ('crc', 'invalid_batch', 'stall', 'session', 'zero', 'tilt', 'speed'):
        peer, _, _, result = execute(fault=fault)
        assert result['fault'], (fault, result)
        assert len(commands(peer, 2)) == 2, (fault, 'RUN continued after fault', result)
        assert_stop(peer, result)
        assert result['cycles'] == 1, result
    peer, _, _, result = execute(partial_write=True)
    assert result['fault'] and [x['values'][3] for x in peer.commands] == [2, 0], result
    assert result['counts']['run_write_attempts'] == 1 and result['counts']['command_run'] == 0, result
    assert_stop(peer, result)
    peer, _, _, result = execute(fail_log=True)
    assert result['fault'] and result['log_error'], result
    assert [x['values'][3] for x in peer.commands] == [2, 0], result
    assert_stop(peer, result)
    peer, _, _, result = execute(seconds=.62, two_cycles=True, off_fault=True)
    assert result['fault'] and result['cycles'] == 1, result
    assert len(commands(peer, 0)) == 1 and result['normal_cycles_completed'] == 0, result
    assert_stop(peer, result)

    class BrokenRuntime(Runtime):
        def infer(self, obs):
            raise RuntimeError('simulated inference failure before first RUN')

    peer, _, _, result = execute(runtime=BrokenRuntime())
    assert result['fault'] and not commands(peer, 2), result
    assert_stop(peer, result)
    print('PASS sticky CRC/invalid-good batch, lost data, session/zero, tilt/speed, partial write and persistent log-failure STOP')


def coalesced_rl_event_checks():
    from .ground_runtime import GroundMonitor
    entry = (1 << 1) | (1 << 11)

    def waiting(*, hip=False):
        monitor = GroundMonitor(Runtime())
        monitor.receive(Frame(HELLO, 1, 1, 0, hello(1)), 0.)
        monitor.receive(Frame(CONTROL_STATUS, 1, 2, 1000, status_payload()), .001)
        monitor.receive(Frame(FULL_STATE, 1, 3, 2000, standing_payload()), .002)
        monitor.receive(Frame(CONTROL_STATUS, 1, 4, 10000,
                              status_payload(7, mode=2, hip=hip, event=2, pending=entry)), .01)
        monitor.receive(Frame(FULL_STATE, 1, 5, 11000,
                              standing_payload(7, mode=2, hip=hip)), .011)
        assert monitor.phase == 'WAIT_STABLE' and monitor.off_token == (1, 99, 6)
        return monitor

    monitor = waiting()
    old = (monitor.full_frame, monitor.full_at, monitor.stable_since)
    # Hip enable creates a newer event before ACK clears the earlier RL_ENTER.
    monitor.receive(Frame(CONTROL_STATUS, 1, 6, 14000,
                          status_payload(7, mode=2, hip=True, event=3, pending=entry)), .014)
    assert monitor.off_token == (1, 99, 6) and not monitor.run_abort_reason
    assert (monitor.full_frame, monitor.full_at, monitor.stable_since) == old
    assert monitor.prepare(.014) is None and monitor.runtime.calls == 0
    for i in range(11):
        at = .02 + i * .01
        monitor.receive(Frame(FULL_STATE, 1, 7 + i, round(at * 1_000_000),
                              standing_payload(7, mode=2, hip=True)), at)
        payload = monitor.prepare(at)
        assert (payload is not None) == (i == 10), 'Require a new hip-enabled FULL and 100ms hold'
    assert monitor.runtime.calls == 1

    # The exception ends at the first RUN; inherited runtime invalidation stays sticky.
    monitor.begin_send(payload)
    monitor.receive(Frame(CONTROL_STATUS, 1, 18, 121000,
                          status_payload(7, mode=2, hip=True, event=4, pending=entry)), .121)
    assert monitor.run_abort_reason and monitor.off_token is None

    # Neither an informational status nor repeated events renew FULL source time,
    # the startup hold, or the 30ms source TTL (which is tighter than 50ms age).
    for delayed_at in (.036, .07):
        monitor = waiting(hip=True)
        old = (monitor.full_frame, monitor.full_at, monitor.stable_since)
        monitor.receive(Frame(CONTROL_STATUS, 1, 6, round(delayed_at * 1_000_000),
                              status_payload(7, mode=2, hip=True, event=3,
                                             pending=entry | (1 << 9))), delayed_at)
        assert (monitor.full_frame, monitor.full_at, monitor.stable_since) == old
        assert monitor.prepare(delayed_at) is None and monitor.off_token is None
        assert monitor.runtime.calls == 0

    # Boot/exit/zero/RC events and an unrecognized bit must retain invalidation.
    for bit in (0, 2, 3, 4, 5, 6, 7, 8, 10, 12):
        monitor = waiting()
        monitor.receive(Frame(CONTROL_STATUS, 1, 6, 14000,
                              status_payload(7, mode=2, hip=True, event=3,
                                             pending=entry | (1 << bit))), .014)
        assert monitor.off_token is None, bit
        monitor.receive(Frame(FULL_STATE, 1, 7, 15000,
                              standing_payload(7, mode=2, hip=True)), .015)
        assert monitor.prepare(.015) is None and monitor.runtime.calls == 0

    for fields in ({'zero': 100}, {'mode': 0}, {'fault': 1}, {'hip': False}):
        monitor = waiting(hip=True)
        values = dict(mode=2, hip=True, event=3, pending=entry)
        values.update(fields)
        monitor.receive(Frame(CONTROL_STATUS, 1, 6, 14000,
                              status_payload(7, **values)), .014)
        assert monitor.off_token is None, fields
        assert monitor.prepare(.014) is None and monitor.runtime.calls == 0
    monitor = waiting()
    monitor.receive(Frame(HELLO, 2, 1, 14000, hello(1)), .014)
    assert monitor.off_token is None and monitor.prepare(.014) is None
    print('PASS coalesced startup RL_ENTER, unchanged FULL age/hold, TTL expiry and harmful-transition invalidation')


def full_logging_checks():
    peer, _, records, result = execute()
    rows = [value for kind, value in records if kind == 'full_state']
    accepted = [row for row in rows if row['processing_status'] == 'accepted']
    assert len(accepted) == result['counts']['full'], 'Every cached FULL must be recorded'
    assert len(rows) >= 24, 'Full logging must not fall back to the 5Hz snapshots'
    by_source = {(row['session'], row['sequence'], row['sample_time_us']): row for row in accepted}
    for kind, command in records:
        if kind == 'command_sent' and command['mode'] == 2:
            source = by_source[command['session'], command['reference_sequence'], command['reference_sample_us']]
            assert source['full']['mode_epoch'] == command['mode_epoch']
            assert source['full']['zero_epoch'] == command['zero_epoch']
            assert source['decode_error'] is None and not source['run_abort_reason']
            assert len(source['full']['wheel_velocity_rad_s']) == 2
    contract = next(value['signal_contract'] for kind, value in records if kind == 'start')
    assert contract['wheel_order'] == ['right', 'left']
    assert contract['wheel_target_velocity_rad_s'] is None
    assert contract['hip_final_target_position_rad'] == [0., 0., 0., 0.]
    assert contract['hip_ramp_target_position_rad'] is None

    peer, _, records, result = execute(fault='invalid_batch')
    rows = [value for kind, value in records if kind == 'full_state']
    trigger = next(i for i, row in enumerate(rows) if row['full']['flags'] == 0x35)
    assert rows[trigger]['processing_status'] == 'accepted' and rows[trigger]['run_abort_reason']
    assert rows[trigger + 1]['full']['flags'] & 2 and rows[trigger + 1]['run_abort_reason']
    assert len(commands(peer, 2)) == 2 and result['fault']
    assert_stop(peer, result)

    peer, _, records, result = execute(fault='crc')
    discarded = [value for kind, value in records
                 if kind == 'full_state' and value['processing_status'] == 'parser_batch_discarded']
    assert discarded and all(row['run_abort_reason'] == 'parser_error' for row in discarded)
    referenced = {(c['frame'].session, c['values'][0], c['values'][1]) for c in commands(peer, 2)}
    assert not any((r['session'], r['sequence'], r['sample_time_us']) in referenced for r in discarded)
    assert_stop(peer, result)

    peer, _, _, result = execute(fail_log='full_after_run')
    assert result['fault'] and result['log_error'] and len(commands(peer, 2)) == 1
    assert_stop(peer, result)  # Logging failure must not interrupt OFF observation.
    print('PASS every-FULL logging/source joins, invalid-good and discarded CRC batches, full-log failure STOP')


def check_only_and_contract_checks():
    for initial_rl in (False, True):
        peer, runtime, _, result = execute(check_only=True, initial_rl=initial_rl)
        assert not peer.commands and runtime.calls == 0 and result['stop_result'] is None, result
        assert any(f.kind == HELLO_ACK for f in peer.sent_frames)
        assert result['exit_reason'] == 'check_complete', result
    vector = fixture()['complete']
    raw = bytes.fromhex(vector['frame_hex'])
    decoded = Parser().feed(raw)
    assert len(decoded) == 1 and decoded[0].encode() == raw
    full = decode_full(decoded[0].payload)
    assert math.isclose(full['hip_position_rad'][0], -1.4, abs_tol=1e-6)
    print('PASS check-only handshake/ACK without inference/RUN/STOP and canonical full-state reference vector')


def main():
    check_only_and_contract_checks()
    startup_checks()
    coalesced_rl_event_checks()
    full_logging_checks()
    lifecycle_checks()
    fault_checks()
    print('GROUND_OK: targeted deterministic checks passed; no hardware opened')


if __name__ == '__main__':
    main()
