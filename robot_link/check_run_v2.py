"""Targeted offline RUN gate/lease checks. Never opens UART or sends hardware commands."""
from copy import deepcopy
from collections import deque
from contextlib import redirect_stdout
import io
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import time
from unittest.mock import patch
import numpy as np

from .check_full_v2 import full_payload, status
from .full_v2 import COMMAND, COMMAND_PAYLOAD, FULL, FULL_STATE, FullMonitor, serve_full
from .protocol_v2 import CONTROL_STATUS, HELLO, HELLO_ACK, Frame, Parser, hello


class FakeRuntime:
    def __init__(self, *, demo=False, spec=None):
        self.spec = deepcopy(spec) if spec is not None else {
            'observation_schema': 'wheelleg_balance_motor_directions_v3',
            'gyro_preprocessing': {'input_frame': 'base_link',
                                   'policy_frame': 'legacy_base_inertial',
                                   'body_to_policy': np.eye(3).tolist()},
            'proposed_policy_rate_hz': 100, 'wheel_torque_scale_nm': 2.8,
            'hip_zero_rad': [0., 0., 0., 0.],
            'observation_scale': [1.] * 18, 'observation_clip': 10.,
        }
        self.is_demo = demo
        self.n = 18   # full_v2.serve_full warms up with runtime.n inputs (added with V4)
        self.calls = 0

    def infer(self, obs):
        assert obs.shape == (1, 18) and obs.dtype == np.float32 and np.isfinite(obs).all()
        self.calls += 1
        return np.array([[.1, -.2]], dtype=np.float32), np.array([.25, -.5], dtype=np.float32)


def payload(**fields):
    values = list(FULL.unpack(full_payload()))
    names = {'mode_epoch': 0, 'zero_epoch': 1, 'flags': 3,
             'hip_position_valid_mask': 4, 'hip_velocity_valid_mask': 5,
             'hip_model_valid_mask': 6, 'wheel_model_valid_mask': 8, 'reference_mask': 12}
    values[3] = 0x37  # IMU, full valid, hip enabled, RC, RL; wheel need not be on yet.
    for key, value in fields.items():
        values[names[key]] = value
    return FULL.pack(*values)


def ready(*, full=None):
    monitor = FullMonitor(profile=5, baud=460800, mode='run', runtime=FakeRuntime())
    monitor.receive(Frame(HELLO, 1, 1, 0, hello(1)), 0)
    monitor.receive(Frame(CONTROL_STATUS, 1, 2, 0, status()), 0)
    monitor.receive(Frame(FULL_STATE, 1, 3, 100000, payload() if full is None else full), 0)
    return monitor


def expect_error(**kwargs):
    args = dict(profile=5, baud=460800, mode='run', runtime=FakeRuntime())
    args.update(kwargs)
    try:
        FullMonitor(**args)
    except ValueError:
        return
    raise AssertionError(f'RUN configuration unexpectedly permitted: {kwargs}')


def start_attempt(monitor, *, complete=True):
    request = monitor.prepare(.001)
    assert request is not None and monitor.pending_is_current(request, .001)
    assert monitor.counts['command_run'] == 0 and not monitor.run_started
    monitor.begin_send(request)
    assert monitor.run_started and monitor.counts['run_write_attempts'] == 1
    assert monitor.counts['command_run'] == 0
    if complete:
        monitor.mark_sent(request, .002)
    return request


def remains_aborted(monitor, *, session=1, sequence=10, epoch=7, zero=99):
    assert monitor.run_abort_reason
    monitor.receive(Frame(FULL_STATE, session, sequence, 120000,
                          payload(mode_epoch=epoch, zero_epoch=zero)), .011)
    assert monitor.prepare(.012) is None
    assert monitor.run_abort_reason


class FakeChannel:
    """In-memory MCU peer; no socket/UART and no actuator side effects."""
    def __init__(self, *, fail_first_run=False):
        self.incoming = deque([Frame(HELLO, 1, 1, 0, hello(1)).encode()])
        self.last_sequence = 1
        self.sample_us = 90000
        self.next_full = float('inf')
        self.commands = []
        self.fail_first_run = fail_first_run
        self.failed = False
        self.stopped = False
        self.closed = False

    def enqueue(self, kind, value):
        self.last_sequence += 1
        self.sample_us += 10000
        self.incoming.append(Frame(kind, 1, self.last_sequence, self.sample_us, value).encode())

    def send(self, raw):
        frames = Parser().feed(raw)
        assert len(frames) == 1
        frame = frames[0]
        if frame.kind == HELLO_ACK:
            self.enqueue(CONTROL_STATUS, status())
            self.enqueue(FULL_STATE, payload())
            self.next_full = time.perf_counter()+.01
        elif frame.kind == COMMAND:
            values = COMMAND_PAYLOAD.unpack(frame.payload)
            self.commands.append(values)
            if values[3] == 2 and self.fail_first_run and not self.failed:
                self.failed = True
                raise OSError('simulated partial RUN write')
            if values[3] == 0:
                self.stopped = True
                off = bytearray(status(event=2))
                off[0] = 8  # Mode epoch increments on STOP.
                off[16] = off[18] = off[19] = 0
                self.enqueue(CONTROL_STATUS, bytes(off))
                self.enqueue(FULL_STATE, payload(mode_epoch=8, flags=0x13))

    def receive(self, timeout=0):
        if not self.incoming and not self.stopped and time.perf_counter() >= self.next_full:
            self.enqueue(FULL_STATE, payload())
            self.next_full = time.perf_counter()+.01
        if self.incoming:
            return self.incoming.popleft()
        if timeout:
            time.sleep(min(timeout, .001))
        return b''

    def close(self):
        self.closed = True


def lifecycle_check():
    with TemporaryDirectory(prefix='wheelleg-run-check-') as temp:
        base = Path(temp)
        def execute(mode, *, fail=False):
            channel = FakeChannel(fail_first_run=fail)
            args = SimpleNamespace(policy_dir=base/'fake-policy', profile=5, baud=460800,
                                   mode=mode, seconds=.018, log=base/f'{mode}-{fail}.jsonl')
            with patch('robot_interface.observation.load_spec', return_value=FakeRuntime().spec), \
                 patch('robot_interface.policy_runtime.PolicyRuntime',
                       side_effect=lambda path, spec: FakeRuntime(spec=spec)), \
                 redirect_stdout(io.StringIO()):
                result = serve_full(channel, args)
            assert channel.closed
            return channel, result

        channel, result = execute('run')
        modes = [values[3] for values in channel.commands]
        assert modes and modes[0] == 2 and modes[-1] == 0
        assert result['exit_reason'] == 'duration_complete'
        assert result['stop_result'] == {'attempted': True, 'packet_written': True,
                                         'outputs_disabled_observed': True}

        channel, result = execute('run', fail=True)
        assert [values[3] for values in channel.commands] == [2, 0]
        assert 'simulated partial RUN write' in result['exit_reason']
        assert result['counts']['run_write_attempts'] == 1
        assert result['counts']['command_run'] == 0 and result['counts']['command_stop'] == 1
        assert result['stop_result']['packet_written'] and result['stop_result']['outputs_disabled_observed']

        for mode in ('monitor', 'test'):
            channel, result = execute(mode)
            assert result['stop_result'] is None
            assert all(values[3] == 1 for values in channel.commands)
            if mode == 'test': assert channel.commands
            else: assert not channel.commands
    print('PASS real serve_full: bounded RUN ends with observed STOP; partial-write STOP; monitor/TEST isolation')


def main():
    expect_error(profile=3)
    expect_error(baud=230400)
    expect_error(runtime=None)
    expect_error(runtime=FakeRuntime(demo=True))
    for field, invalid in (('observation_schema', 'wheelleg_balance_v1'),
                           ('observation_schema', 'wheelleg_balance_motor_directions_v2'),
                           ('proposed_policy_rate_hz', 50), ('wheel_torque_scale_nm', 3.5)):
        runtime = FakeRuntime()
        runtime.spec[field] = invalid
        expect_error(runtime=runtime)
    runtime = FakeRuntime()
    del runtime.spec['gyro_preprocessing']
    expect_error(runtime=runtime)
    print('PASS RUN requires profile5 / 460800 / trained body-gyro-v3 / 100Hz / 2.8Nm; rejects legacy or missing adapter')

    for fields, reason in (({'hip_model_valid_mask': 0, 'reference_mask': 0}, 'hip_model_valid_mask'),
                           ({'flags': 0x33}, 'hip_output_not_enabled'),
                           ({'flags': 0x35}, 'full_or_imu_or_remote_invalid')):
        m = ready(full=payload(**fields))
        assert m.prepare(.001) is None and reason in m.last_gate
        assert m.runtime.calls == 0 and not m.run_started
        assert m.counts['command_run'] == m.counts['run_write_attempts'] == 0
    print('PASS missing reference, invalid FULL and disabled hip inhibit inference/RUN')

    m = ready()
    request = start_attempt(m)
    v = COMMAND_PAYLOAD.unpack(request)
    assert v == (3, 100000, 30, 2, 0, .25, -.5, 7, 99)
    assert m.counts['command_run'] == 1 and m.counts['command_test'] == 0
    assert m.prepare(.003) is None and m.runtime.calls == 1
    assert not m.wheel_output_seen  # First RUN does not require already-running wheels.
    m.receive(Frame(FULL_STATE, 1, 4, 110000, payload()), .01)
    assert not m.pending_is_current(request, .011)
    next_request = m.prepare(.011)
    assert next_request is not None and COMMAND_PAYLOAD.unpack(next_request)[:2] == (4, 110000)
    m.begin_send(next_request)
    m.mark_sent(next_request, .012)
    assert m.counts['command_run'] == m.counts['run_write_attempts'] == 2
    assert abs(m.snapshot(.012)['run_send_rate_hz']-100) < 1e-6
    print('PASS RUN mode/TTL/source identity, latest-only requests and actual-send counters')

    # A failed/partial first write still latches RUN ownership and an abort.
    m = ready()
    start_attempt(m, complete=False)
    parser = Parser()
    damaged = bytearray(Frame(FULL_STATE, 1, 4, 110000, payload()).encode())
    damaged[-1] ^= 1
    assert parser.feed(damaged) == [] and parser.stats['bad_crc'] == 1
    m.clear_full('parser_error')  # serve_full uses this path after parser error.
    remains_aborted(m)
    assert m.counts['command_run'] == 0 and m.counts['run_write_attempts'] == 1

    for change in ('epoch', 'session', 'hip_disabled', 'source_late'):
        m = ready()
        start_attempt(m)
        if change == 'epoch':
            changed = bytearray(status(event=2))
            changed[0] = 8
            m.receive(Frame(CONTROL_STATUS, 1, 4, 110000, bytes(changed)), .01)
            remains_aborted(m, epoch=8)
        elif change == 'session':
            m.receive(Frame(HELLO, 2, 1, 0, hello(1)), .01)
            m.receive(Frame(CONTROL_STATUS, 2, 2, 0, status()), .011)
            remains_aborted(m, session=2)
        elif change == 'hip_disabled':
            m.receive(Frame(FULL_STATE, 1, 4, 110000, payload(flags=0x33)), .01)
            assert m.prepare(.011) is None and 'hip_output_not_enabled' in m.run_abort_reason
            remains_aborted(m)
        else:
            assert m.prepare(.030) is None and 'known_late_reference' in m.run_abort_reason
            remains_aborted(m)
        assert m.counts['command_run'] == 1
    print('PASS first-write CRC, epoch/session changes and stale/disabled feedback latch RUN off')
    lifecycle_check()


if __name__ == '__main__':
    main()
