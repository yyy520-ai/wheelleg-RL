"""Model-free profile-9 UART check. Only handshake and event ACKs can be written."""
import argparse
from contextlib import redirect_stdout
import json
import math
from pathlib import Path
from statistics import median
from types import SimpleNamespace

from .full_v2 import serve_full
from .protocol_v2 import EVENT_ACK, HELLO_ACK, Parser
from .transport import Channel


class AckOnlyChannel:
    """Fence the transport itself against any motor command, including STOP."""
    def __init__(self, channel):
        self.channel = channel
        self.acks_written = 0

    def receive(self, timeout=.002):
        return self.channel.receive(timeout)

    def send(self, raw):
        frames = Parser().feed(raw)
        if (len(frames) != 1 or frames[0].encode() != raw or
                frames[0].kind not in (HELLO_ACK, EVENT_ACK)):
            raise RuntimeError('Communication check permits only handshake/event ACKs')
        self.channel.send(raw)
        self.acks_written += 1

    def close(self):
        self.channel.close()


def summarize(result, log_path, acks_written, profile=9):
    snapshot = result['snapshot']
    full = snapshot.get('full') or {}
    frames = []
    ended_us = None
    for line in Path(log_path).read_text(encoding='utf-8').splitlines():
        row = json.loads(line)
        if row.get('kind') == 'full_state' and row.get('processing_status') == 'accepted':
            frames.append(row)
        if row.get('kind') == 'end':
            ended_us = row['host_monotonic_us']
    last_age_ms = (None if not frames or ended_us is None else
                   max(0.,(ended_us-frames[-1]['host_receive_monotonic_us'])/1000))
    intervals = [(b['sample_time_us']-a['sample_time_us'])/1000
                 for a,b in zip(frames,frames[1:])
                 if a['session']==b['session'] and b['sample_time_us']>a['sample_time_us']]
    parser_errors = {key: result['parser'][key]
                     for key in ('bad_header','bad_crc','partial_timeout')}
    ok = bool(snapshot.get('profile') == profile and snapshot.get('profile_confirmed_by_full_state')
              and result['counts']['full'] > 0 and result['counts']['status'] > 0
              and not any(parser_errors.values()) and not result['counts']['invalid']
              and len(frames) >= 20 and last_age_ms is not None and last_age_ms <= 100
              and 'status_stale' not in snapshot.get('diagnostic_gates', [])
              and result['exit_reason'] == 'duration_complete'
              and not result['motor_commands_sent'] and acks_written > 0)
    return {
        'communication_ok': ok, 'profile': profile, 'baud': 460800,
        'exit_reason': result['exit_reason'], 'acks_written': acks_written,
        'full_frames': result['counts']['full'], 'status_frames': result['counts']['status'],
        'parser_errors': parser_errors, 'invalid_frames': result['counts']['invalid'],
        'mcu_state_rate_hz': None if not intervals else round(1000*len(intervals)/sum(intervals),2),
        'median_mcu_state_interval_ms': None if not intervals else median(intervals),
        'last_state_age_ms': last_age_ms,
        'motor_commands_sent': result['motor_commands_sent'],
        'status': snapshot.get('status'), 'readiness': snapshot.get('readiness'),
        'feedback': {key:full.get(key) for key in (
            'imu_age_ms','rpy_rad','hip_age_ms','wheel_age_ms',
            'reference_mask','hip_model_valid_mask','wheel_model_valid_mask',
            'hip_position_rad','hip_velocity_rad_s','wheel_velocity_rad_s',
            'dm_fault_mask','joint_fault_mask','hip_control_state','hip_stance_ready',
            'rc_channels','rc_age_ms','rc_sequence','hip_requested_rad','hip_target_rad',
            'hip_rl_active','hip_torque_active','hip_requested_torque_nm','hip_submitted_torque_nm')},
        'log': str(log_path),
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', type=int, choices=(9,), default=9)
    parser.add_argument('--serial', required=True)
    parser.add_argument('--seconds', type=float, default=10.)
    parser.add_argument('--log', type=Path, default=Path('logs/link-check.jsonl'))
    args = parser.parse_args(argv)
    if not math.isfinite(args.seconds) or not 1 <= args.seconds <= 60:
        parser.error('--seconds must be in [1,60]')
    # Never mix launches in a rate estimate or overwrite an earlier check.
    args.log.parent.mkdir(parents=True, exist_ok=True)
    if any(path.exists() for path in (args.log, args.log.with_suffix('.console.jsonl'),
                                      args.log.with_suffix('.summary.json'))):
        from datetime import datetime
        args.log = args.log.with_name(args.log.stem+'-'+datetime.now().strftime('%Y%m%d-%H%M%S-%f')+args.log.suffix)
    options = SimpleNamespace(profile=args.profile, baud=460800, mode='monitor', seconds=args.seconds,
                              policy_dir=None, log_full_state=True, log=args.log)
    print(f'检查 profile {args.profile}，串口 {args.serial}，460800 波特，{args.seconds:g} 秒；仅发送通信 ACK。', flush=True)
    try:
        channel = AckOnlyChannel(Channel.uart(args.serial,460800))
        try:
            console_path = args.log.with_suffix('.console.jsonl')
            with console_path.open('x',encoding='utf-8') as console, redirect_stdout(console):
                result = serve_full(channel,options)
        finally:
            channel.close()
        summary = summarize(result,args.log,channel.acks_written,args.profile)
        args.log.with_suffix('.summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n')
        print(json.dumps(summary,ensure_ascii=False,indent=2))
        return 0 if summary['communication_ok'] else 1
    except (Exception,KeyboardInterrupt) as exc:
        print(json.dumps({'communication_ok':False,'error':type(exc).__name__+': '+str(exc),
                          'log':str(args.log)},ensure_ascii=False))
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
