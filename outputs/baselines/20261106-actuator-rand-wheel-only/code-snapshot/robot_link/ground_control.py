"""Pi ground-control entry point. No motor output unless --run is explicit."""
import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import sys
import threading
import time

from .transport import Channel


class RollingJSONL:
    """Bounded history across launches, with buffered writes in the control loop."""
    def __init__(self, path, max_bytes=20 * 1024 * 1024, backups=4):
        self.path = Path(path)
        self.max_bytes, self.backups = max_bytes, backups
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.stream = self.path.open('ab', buffering=65536)
        self.size = self.path.stat().st_size
        self.last_flush = time.monotonic()

    def __call__(self, kind, value):
        data = (json.dumps({'host_monotonic_us': time.perf_counter_ns() // 1000,
                            'kind': kind, **value}, ensure_ascii=False, allow_nan=False) + '\n').encode('utf-8')
        if self.size and self.size + len(data) > self.max_bytes:
            self.stream.close()
            for index in range(self.backups, 0, -1):
                source = self.path if index == 1 else Path(str(self.path) + f'.{index-1}')
                destination = Path(str(self.path) + f'.{index}')
                if source.exists():
                    os.replace(source, destination)
            self.stream = self.path.open('wb', buffering=65536)
            self.size = 0
        self.stream.write(data)
        self.size += len(data)
        now = time.monotonic()
        if now - self.last_flush >= 1 or kind in ('start', 'end', 'fault', 'stop_result', 'state'):
            self.stream.flush()
            self.last_flush = now

    def close(self):
        self.stream.close()


@contextmanager
def instance_lock(path):
    """Keep check/run from opening the same deployment concurrently on the Pi."""
    import fcntl
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('a+', encoding='utf-8') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('另一个正式上位机进程正在运行，请先结束它') from exc
        lock.seek(0)
        lock.truncate()
        json.dump({'pid': os.getpid(), 'started_utc': datetime.now(timezone.utc).isoformat()}, lock)
        lock.flush()
        try:
            yield
        finally:
            fcntl.flock(lock, fcntl.LOCK_UN)


@contextmanager
def exit_signals(event):
    previous = {}
    def request_stop(signum, frame):
        event.set()
    for name in ('SIGINT', 'SIGTERM', 'SIGHUP'):
        if hasattr(signal, name):
            signum = getattr(signal, name)
            previous[signum] = signal.signal(signum, request_stop)
    try:
        yield
    finally:
        for signum, handler in previous.items():
            signal.signal(signum, handler)


def read_config(path):
    path = path.resolve()
    config = json.loads(path.read_text(encoding='utf-8'))
    if config.get('schema') != 'wheelleg_ground_v1':
        raise ValueError('Unsupported ground configuration')
    if config.get('profile') != 5 or config.get('baud') != 460800:
        raise ValueError('Ground requires unchanged profile 5 / 460800')
    if config.get('control_mode', 'ground') not in ('ground', 'airborne', 'ground_trial'):
        raise ValueError('Unsupported control_mode; expected ground, airborne or ground_trial')
    if not isinstance(config.get('serial'), str) or not config['serial'].startswith('/dev/'):
        raise ValueError('Explicit Pi serial device required')
    policy = config['policy']
    directory = (path.parent / policy['directory']).resolve()
    hashes = {}
    for name, key in (('policy.onnx', 'onnx_sha256'), ('policy_spec.json', 'spec_sha256')):
        digest = hashlib.sha256((directory / name).read_bytes()).hexdigest()
        if digest != policy.get(key):
            raise ValueError('Policy hash mismatch: ' + name)
        hashes[name] = digest
    logging = config['logging']
    max_bytes, backups = logging['max_bytes'], logging['backups']
    if (type(max_bytes) is not int or not 1024 * 1024 <= max_bytes <= 100 * 1024 * 1024
            or type(backups) is not int or not 1 <= backups <= 10):
        raise ValueError('Invalid bounded log settings')
    log_dir = (path.parent / logging['directory']).resolve()
    return config, directory, hashes, log_dir


def load_runtime(directory):
    import numpy as np
    from robot_interface.observation import GYRO_SCHEMAS, load_spec
    from robot_interface.policy_runtime import PolicyRuntime
    from .ground_runtime import GroundMonitor
    spec = load_spec(directory / 'policy_spec.json')
    if spec['observation_schema'] not in GYRO_SCHEMAS:
        raise ValueError('Ground requires the corrected body-gyro-v3 policy contract')
    if spec.get('action_schema') != 'wheel_joint_normalized_torque_v1':
        raise ValueError('Unexpected action schema')
    zeros = spec['hip_zero_rad']
    if not all(math.isfinite(v) and abs(v) < 1e-9 for v in zeros):
        raise ValueError('Ground stance must match the current MCU zero-radian PD targets')
    runtime = PolicyRuntime(directory / 'policy.onnx', spec)
    GroundMonitor(runtime)  # Enforce the existing trained-policy contract before UART access.
    runtime.infer(np.zeros((1, runtime.n), dtype=np.float32))
    return runtime


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path,
                        default=Path(__file__).resolve().parent.parent / 'ground_config.json')
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--run', action='store_true', help='Continuous policy operation after a new OFF → RL')
    modes.add_argument('--check', action='store_true', help='Read-only handshake/feedback check; default mode')
    modes.add_argument('--validate-only', action='store_true', help='Validate policy and warm up without opening UART')
    parser.add_argument('--check-seconds', type=float, help='Read-only check duration; default 5 seconds')
    args = parser.parse_args(argv)
    if (args.run or args.validate_only) and args.check_seconds is not None:
        parser.error('--check-seconds is only for the read-only check, never a RUN duration')
    if args.check_seconds is None:
        args.check_seconds = 5.
    if not math.isfinite(args.check_seconds) or not 0 < args.check_seconds <= 60:
        parser.error('--check-seconds must be in (0, 60]')
    event = threading.Event()
    log = None
    try:
        config, policy_dir, hashes, log_dir = read_config(args.config)
        runtime = load_runtime(policy_dir)
        control_mode = config.get('control_mode', 'ground')
        from .airborne import AIRBORNE_LIMITS
        from .ground_trial import GROUND_TRIAL_LIMITS
        from robot_interface.observation import gyro_transform_digest
        metadata = {'release': config['release'], 'utc': datetime.now(timezone.utc).isoformat(),
                    'pid': os.getpid(), 'policy_dir': str(policy_dir), 'policy_hashes': hashes,
                    'observation_schema': runtime.spec['observation_schema'],
                    'gyro_transform_sha256': gyro_transform_digest(runtime.spec),
                    'profile': 5, 'baud': 460800, 'ttl_ms': 30,
                    'policy_torque_scale_nm': 2.8,
                    'torque_limit_nm': (AIRBORNE_LIMITS['wheel_torque_cap_nm'] if control_mode == 'airborne' else
                                        GROUND_TRIAL_LIMITS['wheel_torque_cap_nm'] if control_mode == 'ground_trial' else 2.8),
                    'control_mode': control_mode,
                    'airborne_limits': AIRBORNE_LIMITS if control_mode == 'airborne' else None,
                    'ground_trial_limits': GROUND_TRIAL_LIMITS if control_mode == 'ground_trial' else None,
                    'mode': 'run' if args.run else 'check'}
        if args.validate_only:
            print(json.dumps({'validated': True, 'uart_opened': False, **metadata}))
            return 0
        from .ground_runtime import serve_ground
        with instance_lock(log_dir / 'ground.lock'), exit_signals(event):
            log = RollingJSONL(log_dir / ('ground.jsonl' if args.run else 'check.jsonl'),
                               config['logging']['max_bytes'], config['logging']['backups'])
            log('launch', metadata)
            channel = Channel.uart(config['serial'], config['baud'])
            try:
                result = serve_ground(channel, runtime, log, stop_requested=event.is_set,
                                      check_only=not args.run,
                                      seconds=0 if args.run else args.check_seconds,
                                      control_mode=control_mode)
            finally:
                channel.close()
            if not args.run:
                snapshot = result['snapshot']
                parser_stats = result['parser']
                link_ok = bool(snapshot.get('session') and snapshot.get('status')
                               and snapshot.get('profile_confirmed_by_full_state')
                               and result['counts']['full'] > 0
                               and not any(parser_stats[k] for k in
                                           ('bad_header', 'bad_crc', 'partial_timeout')))
                log('check_result', {'link_ok': link_ok,
                                     'readiness': snapshot.get('readiness'),
                                     'commands_sent': result['motor_commands_sent']})
                if not link_ok:
                    result['fault'] = True
                    result['exit_reason'] = 'check_link_not_confirmed'
            print(json.dumps({'exit_reason': result['exit_reason'], 'fault': result['fault'],
                              'stop_result': result.get('stop_result')}, ensure_ascii=False))
            return 1 if result['fault'] else 0
    except (Exception, KeyboardInterrupt) as exc:
        print('正式上位机退出: ' + type(exc).__name__ + ': ' + str(exc), file=sys.stderr)
        return 1
    finally:
        if log is not None:
            try:
                log.close()
            except OSError:
                pass


if __name__ == '__main__':
    raise SystemExit(main())
