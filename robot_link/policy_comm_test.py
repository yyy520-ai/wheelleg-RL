"""Real ONNX workload over profile 6; TEST_ONLY performance measurements, no RUN.

Invalid joint calibration flags are retained and counted. Finite reported
diagnostic joint values may be used to measure compute; production control gates
are unchanged. IMU/fault/numeric checks in build_observation still apply.
"""
import argparse
from collections import Counter, deque
import hashlib
import importlib.util
import json
from pathlib import Path
import struct
import sys
import time

from robot_interface.observation import MOTOR_SCHEMAS, build_observation, load_spec
from robot_interface.policy_runtime import PolicyRuntime
from .full_v2 import decode_full, policy_state, wire_ms


def load_probe(path):
    spec = importlib.util.spec_from_file_location('comm_test_client', path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def compute(frame, runtime):
    start = time.perf_counter_ns()
    state = decode_full(frame.payload)
    obs = build_observation(policy_state(state, frame), runtime.spec)
    built = time.perf_counter_ns()
    _, torque = runtime.infer(obs)
    end = time.perf_counter_ns()
    return state, [float(x) for x in torque], {
        'observation_build_us': (built-start)/1000,
        'runtime_infer_us': (end-built)/1000,
        'compute_total_us': (end-start)/1000,
    }


def main(argv=None):
    repo_client = Path(__file__).resolve().parents[1] / '下位机/RM_Ground_Template/Scripts/comm_test_client.py'
    default_client = repo_client if repo_client.exists() else Path.home() / 'wheelleg/comm_test_client.py'
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--serial', required=True)
    p.add_argument('--policy-dir', type=Path, required=True)
    p.add_argument('--probe-client', type=Path, default=default_client)
    p.add_argument('--seconds', type=float, default=10)
    p.add_argument('--log', type=Path, required=True)
    args = p.parse_args(argv)
    if args.seconds <= 0: p.error('seconds must be positive')
    import serial
    c = load_probe(args.probe_client)
    started = c.clock_us()
    spec = load_spec(args.policy_dir / 'policy_spec.json')
    if spec['observation_schema'] not in MOTOR_SCHEMAS:
        raise ValueError('Requires a motor-directions policy')
    runtime = PolicyRuntime(args.policy_dir / 'policy.onnx', spec)
    if runtime.is_demo: raise ValueError('Expected trained policy, not zero-output demo')
    load_us = c.clock_us()-started
    parser, probe = c.Parser(), c.Probe()
    counts = Counter()
    timings = {k: deque(maxlen=10000) for k in (
        'observation_build_us', 'runtime_infer_us', 'compute_total_us',
        'full_receive_to_send_us', 'serial_write_us')}
    candidate = None
    state_revision = 0
    status_epoch = None
    first_compute = last_compute = None
    failure = None
    args.log.parent.mkdir(parents=True, exist_ok=True)
    with args.log.open('x', encoding='utf-8') as log:
        def record(kind, value):
            log.write(json.dumps({'kind': kind, **value}, ensure_ascii=False)+'\n')

        def summary():
            return {**probe.summary(parser), 'policy_counts': dict(counts),
                    'timing_us': {k: c.distribution(v) for k, v in timings.items()},
                    'first_compute': first_compute, 'last_compute': last_compute,
                    'policy_runtime_load_us': load_us, 'timing_only': True,
                    'policy_inference_included': True, 'control_ready': False,
                    'invalid_joint_values_policy': 'use reported diagnostic values only for TEST_ONLY timing'}

        record('start', {'baud': 460800, 'profile': 6, 'seconds': args.seconds,
                        'policy_dir': str(args.policy_dir.resolve()),
                        'policy_sha256': hashlib.sha256((args.policy_dir/'policy.onnx').read_bytes()).hexdigest(),
                        'policy_spec_sha256': hashlib.sha256((args.policy_dir/'policy_spec.json').read_bytes()).hexdigest(),
                        'host_start_us': c.clock_us(), 'runtime_load_us': load_us,
                        'timing_only': True, 'test_only': True, 'warmup_inferences': 0})
        start = time.perf_counter()
        deadline, next_summary = start+args.seconds, start+1
        try:
            with serial.Serial(args.serial, 460800, timeout=.001, write_timeout=.1, exclusive=True) as port:
                def send(frame):
                    packet = frame.encode()
                    begin = c.clock_us()
                    if port.write(packet) != len(packet): raise OSError('incomplete serial write')
                    return c.clock_us()-begin

                def ingest(raw):
                    nonlocal candidate, state_revision, status_epoch
                    before = sum(parser.counts[k] for k in ('bad_header','bad_crc','partial_timeout'))
                    frames = parser.feed(raw, c.clock_us())
                    damaged = before != sum(parser.counts[k] for k in ('bad_header','bad_crc','partial_timeout'))
                    if damaged:
                        candidate = None
                        state_revision += 1
                    for frame in frames:
                        received = c.clock_us()
                        old_full, old_hello, old_status = (probe.counts[k] for k in ('full','hello','status'))
                        replies, report = probe.receive(frame, received, send_tests=False)
                        for reply in replies: send(reply)
                        if report is not None: record('report', report)
                        if probe.counts['hello'] != old_hello:
                            candidate = None
                            status_epoch = None
                            state_revision += 1
                        if probe.counts['status'] != old_status:
                            new_epoch = struct.unpack_from('<II', frame.payload)
                            if new_epoch != status_epoch: state_revision += 1
                            status_epoch = new_epoch
                            if candidate is not None and frame.payload[:8] != candidate[0].payload[:8]:
                                candidate = None
                        if probe.counts['full'] != old_full and not damaged:
                            if candidate is not None: counts['superseded_full'] += 1
                            candidate = (frame, received)
                        if any(probe.counts[k] for k in ('full_hip_enabled','full_wheel_enabled','status_output_enabled')):
                            raise RuntimeError('Output-enabled flag observed in pure communication test')

                while time.perf_counter() < deadline or (probe.pending and time.perf_counter() < deadline+1):
                    ingest(port.read(min(max(port.in_waiting, 1), 4096)))
                    if candidate is not None and time.perf_counter() < deadline:
                        frame, received = candidate
                        candidate = None
                        revision_before_compute = state_revision
                        try:
                            state, torque, measured = compute(frame, runtime)
                        except (ValueError, RuntimeError) as exc:
                            counts['inference_errors'] += 1
                            record('inference_error', {'reference_sequence': frame.sequence, 'error': str(exc)})
                        else:
                            counts['inferences'] += 1
                            counts['inferences_on_invalid_full'] += int(not bool(state['flags'] & 2))
                            for k, value in measured.items(): timings[k].append(value)
                            detail = {'reference_sequence': frame.sequence,
                                      'reference_sample_us': frame.timestamp_us,
                                      'full_flags': state['flags'],
                                      'hip_model_valid_mask': state['hip_model_valid_mask'],
                                      'wheel_model_valid_mask': state['wheel_model_valid_mask'],
                                      'requested_torque_nm': torque, **measured}
                            if first_compute is None: first_compute = detail.copy()
                            last_compute = detail.copy()
                            # Consume state/epoch changes that arrived during compute.
                            if port.in_waiting: ingest(port.read(min(port.in_waiting, 4096)))
                            epoch = struct.unpack_from('<II', frame.payload)
                            waited_ms = (c.clock_us()-received)/1000
                            lower_bound_ms = state['snapshot_age_ms']+wire_ms(182,460800)+waited_ms+wire_ms(58,460800)
                            if (candidate is not None or frame.session != probe.session or
                                state_revision != revision_before_compute or
                                (status_epoch is not None and status_epoch != epoch)):
                                counts['superseded_inferences'] += 1
                                detail['sent'] = False
                            elif time.perf_counter() >= deadline or lower_bound_ms >= 30:
                                counts['late_inferences'] += 1
                                detail['sent'] = False
                            else:
                                stamp = c.clock_us()  # after inference, immediately before encoding/write
                                request = probe.make_request(frame, stamp, torque)
                                write_us = send(request)
                                timings['full_receive_to_send_us'].append(stamp-received)
                                timings['serial_write_us'].append(write_us)
                                counts['policy_requests_sent'] += 1
                                detail.update(sent=True, request_sequence=request.sequence,
                                              request_host_us=stamp, full_receive_to_send_us=stamp-received,
                                              serial_write_us=write_us)
                            record('inference', detail)
                    probe.expire(c.clock_us())
                    if time.perf_counter() >= next_summary:
                        record('summary', summary())
                        log.flush()
                        next_summary = time.perf_counter()+1
        except (OSError, RuntimeError, KeyboardInterrupt) as exc:
            failure = type(exc).__name__+': '+str(exc)
        probe.counts['missing_reports'] += len(probe.pending)
        probe.pending.clear()
        if not probe.counts['reports'] and failure is None: failure = 'No matched policy TEST_ONLY receipts'
        result = summary()
        result['error'] = failure
        record('end', result)
        print(json.dumps(result, ensure_ascii=False), flush=True)
    return 2 if failure else 0


if __name__ == '__main__':
    raise SystemExit(main())
