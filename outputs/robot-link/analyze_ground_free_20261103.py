"""Read-only audit of a free-balance run ending in a USB disconnect."""
from pathlib import Path
import json
import math
import zipfile

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent
STEM = 'ground-free-20261103-01'
with zipfile.ZipFile(ROOT / (STEM + '.zip')) as archive:
    with archive.open('logs/ground.jsonl') as stream:
        rows = [json.loads(line) for line in stream]
    remote_summary = json.loads(archive.read('ground-free-20261103-01-summary.json'))
commands = [r for r in rows if r['kind'] == 'command_sent' and r['mode'] == 2]
sources = {(r['session'], r['sequence'], r['sample_time_us']): r for r in rows
           if r['kind'] == 'full_state' and r.get('full') and r.get('processing_status') == 'accepted'}
joined = [sources[(r['session'], r['reference_sequence'], r['reference_sample_us'])] for r in commands]
start = commands[0]['host_monotonic_us']
t = np.array([(r['host_monotonic_us'] - start) / 1e6 for r in commands])
pitch = np.degrees([r['full']['rpy_rad'][1] for r in joined])
roll = np.degrees([r['full']['rpy_rad'][0] for r in joined])
gyro = np.array([r['full']['gyro_body_rad_s'] for r in joined])
speed = np.array([r['full']['wheel_velocity_rad_s'] for r in joined])
wire = np.array([r['wheel_torque_nm'] for r in commands])
raw = np.array([r['raw_policy_torque_nm'] for r in commands])
history = np.array([r['full']['previous_wheel_torque_nm'] for r in joined])
infer = np.array([r['infer_ms'] for r in commands])
dt = np.diff(t) * 1000
begin = next(r for r in rows if r['kind'] == 'stop_begin')
stop = next(r for r in rows if r['kind'] == 'stop_end')
end = next(r for r in reversed(rows) if r['kind'] == 'end')

def distribution(values):
    return {k: float(v) for k, v in zip(('min', 'median', 'p95', 'max'),
                                      np.percentile(values, [0, 50, 95, 100]))}

def range_info(values):
    return {'first': float(values[0]), 'last': float(values[-1]), 'min': float(values.min()),
            'max': float(values.max()), 'rms': float(np.sqrt(np.mean(values ** 2)))}

smoothed = np.convolve(np.pad(pitch, (4, 4), mode='edge'), np.ones(9) / 9, mode='valid')
delta = np.diff(smoothed)
peaks = np.flatnonzero((delta[:-1] > 0) & (delta[1:] <= 0)) + 1
troughs = np.flatnonzero((delta[:-1] < 0) & (delta[1:] >= 0)) + 1
candidates = [{'t_s': float(t[i]), 'pitch_deg': float(smoothed[i]), 'type': kind}
           for indices, kind in ((peaks, 'peak'), (troughs, 'trough')) for i in indices]
candidates.sort(key=lambda r: r['t_s'])
extrema = []
for item in candidates:
    if not extrema:
        extrema.append(item)
    elif item['type'] == extrema[-1]['type']:
        direction = 1 if item['type'] == 'peak' else -1
        if direction * item['pitch_deg'] > direction * extrema[-1]['pitch_deg']:
            extrema[-1] = item
    elif (item['t_s'] - extrema[-1]['t_s'] >= .15 and
          abs(item['pitch_deg'] - extrema[-1]['pitch_deg']) >= .5):
        extrema.append(item)
segments = []
for second in range(math.ceil(float(t[-1]))):
    selected = (t >= second) & (t < second + 1)
    segments.append({'second': second, 'pitch_range_deg': [float(pitch[selected].min()), float(pitch[selected].max())],
                     'wheel_abs_peak_rad_s_right_left': np.abs(speed[selected]).max(axis=0).tolist(),
                     'wire_abs_peak_nm_right_left': np.abs(wire[selected]).max(axis=0).tolist()})
report = {
    'task_date': '2026-11-03', 'archive': str(ROOT / (STEM + '.zip')),
    'run_commands': len(commands), 'joined_sources': len(joined),
    'run_command_span_s': float(t[-1]), 'first_run_to_stop_s': (begin['host_monotonic_us'] - start) / 1e6,
    'run_rate_hz': (len(commands) - 1) / float(t[-1]),
    'command_interval_ms': distribution(dt), 'inference_ms': distribution(infer),
    'exit_reason': end['exit_reason'], 'fault': end['fault'],
    'stop_attempt_duration_ms': (stop['host_monotonic_us'] - begin['host_monotonic_us']) / 1000,
    'stop_result': end['stop_result'], 'parser': end['parser'], 'service': remote_summary['service'],
    'pitch_deg': range_info(pitch), 'roll_deg': range_info(roll),
    'gyro_y_rad_s': range_info(gyro[:, 1]),
    'wheel_rad_s_right_left': [range_info(speed[:, i]) for i in range(2)],
    'wheel_abs_peak_rpm_right_left': (np.abs(speed).max(axis=0) * 60 / (2 * math.pi)).tolist(),
    'wheel_velocity_correlation_right_left': float(np.corrcoef(speed.T)[0, 1]),
    'wheel_nonzero_over_0_2_rad_s_count_right_left': (np.abs(speed) > .2).sum(axis=0).tolist(),
    'raw_abs_peak_nm_right_left': np.abs(raw).max(axis=0).tolist(),
    'wire_abs_peak_nm_right_left': np.abs(wire).max(axis=0).tolist(),
    'cap_changed_commands': int(np.any(np.abs(raw - wire) > 1e-6, axis=1).sum()),
    'history_abs_peak_nm_right_left': np.abs(history).max(axis=0).tolist(),
    'source_wheel_enable_count': sum(bool(r['full']['flags'] & 8) for r in joined),
    'source_hip_enable_count': sum(bool(r['full']['flags'] & 4) for r in joined),
    'pitch_turning_points_90ms_smoothed_min_excursion_0_5deg': extrema,
    'one_second_segments': segments,
    'final_feedback_before_disconnect': end['snapshot']['full'],
    'interpretation_limits': [
        'User reported front/back boundary encounters; physical contact details require their observation.',
        'This free-balance run ended with a USB disconnect. It does not prove sustained balance.',
        'This policy commands torque; there is no commanded wheel speed in this protocol.',
        'STOP write failed on the disconnected serial port; the end snapshot is old active feedback and cannot confirm subsequent motor shutdown.',
    ],
}
(ROOT / (STEM + '-analysis.json')).write_text(json.dumps(report, indent=2), encoding='utf-8')

fig, axes = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True, constrained_layout=True)
axes[0].plot(t, pitch, label='Pitch', color='#2159aa')
axes[0].plot(t, roll, label='Roll', color='#b16b19', alpha=.8)
axes[0].axhline(0, color='gray', lw=.5)
axes[0].set_ylabel('Angle (deg)')
axes[0].set_title('Free-balance trial: 833 commands, USB disconnect at 8.33 s')
for i, label, color in ((0, 'Right', '#245baf'), (1, 'Left', '#d17424')):
    axes[1].plot(t, speed[:, i] * 60 / (2 * math.pi), label=label, color=color)
    axes[2].plot(t, wire[:, i], label=f'{label} sent', color=color)
    if np.any(np.abs(raw[:, i] - wire[:, i]) > 1e-6):
        axes[2].plot(t, raw[:, i], '--', label=f'{label} raw', color=color, alpha=.5)
axes[1].set_ylabel('Wheel speed (rpm)')
axes[2].set_ylabel('Torque request (N m)')
axes[2].set_xlabel('Time from first RUN command (s)')
torque_extent = max(.86, float(np.abs(raw).max())*1.08)
axes[2].set_ylim(-torque_extent, torque_extent)
axes[2].axhline(.8, color='gray', lw=.7, ls=':')
axes[2].axhline(-.8, color='gray', lw=.7, ls=':')
for ax in axes:
    ax.grid(True, alpha=.2)
    ax.legend(loc='upper left', ncol=2)
    ax.set_xlim(0, math.ceil(float(t[-1])))
    ax.axvline((begin['host_monotonic_us'] - start)/1e6, color='#a62323', ls='--', lw=1)
fig.savefig(ROOT / (STEM + '-plot.png'), dpi=160)
print(json.dumps({k: v for k, v in report.items() if k not in ('final_feedback_before_disconnect', 'interpretation_limits')}, indent=2))
