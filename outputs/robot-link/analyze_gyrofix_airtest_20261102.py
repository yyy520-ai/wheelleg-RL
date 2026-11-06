"""Read-only analysis of the fixed-body, free-wheel gyrofix test."""
import hashlib
import json
from pathlib import Path
import zipfile

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent
ARCHIVE = ROOT / 'gyrofix-airtest-20261102-01.zip'
with zipfile.ZipFile(ARCHIVE) as archive:
    rows = [json.loads(line) for line in archive.read('logs/ground.jsonl').splitlines()]
states = {(r['session'], r['sequence'], r['sample_time_us']): r
          for r in rows if r['kind'] == 'full_state' and r.get('full')}
commands = [r for r in rows if r['kind'] == 'command_sent' and r['mode'] == 2]
records = [states[(r['session'], r['reference_sequence'], r['reference_sample_us'])]
           for r in commands]
full = [r['full'] for r in records]
t = (np.array([r['host_monotonic_us'] for r in commands]) - commands[0]['host_monotonic_us']) / 1e6
sample_t = (np.array([r['reference_sample_us'] for r in commands]) - commands[0]['reference_sample_us']) / 1e6
tau = np.array([r['wheel_torque_nm'] for r in commands])
speed = np.array([r['wheel_velocity_rad_s'] for r in full])
pitch = np.rad2deg(np.array([r['rpy_rad'][1] for r in full]))
gyro = np.array([r['gyro_body_rad_s'] for r in full])
u = (tau[:, 1] - tau[:, 0]) / 2
w = (speed[:, 1] - speed[:, 0]) / 2
infer = np.array([r['infer_ms'] for r in commands])
dt = np.diff(t)
accel100 = (speed[10:] - speed[:-10]) / (sample_t[10:] - sample_t[:-10])[:, None]
step = np.diff(tau, axis=0)

def at(i):
    return {'time_s': float(t[i]), 'pitch_deg': float(pitch[i]),
            'gyro_body_rad_s': gyro[i].tolist(), 'wheel_velocity_right_left_rad_s': speed[i].tolist(),
            'wheel_velocity_right_left_rpm': (speed[i] * 60 / (2*np.pi)).tolist(),
            'command_right_left_nm': tau[i].tolist(), 'common_forward_torque_nm': float(u[i]),
            'common_forward_speed_rad_s': float(w[i])}

end = next(r for r in reversed(rows) if r['kind'] == 'end')
stop_begin = next(r for r in rows if r['kind'] == 'stop_begin')
stop_end = next(r for r in rows if r['kind'] == 'stop_end')
summary = {
    'archive_sha256': hashlib.sha256(ARCHIVE.read_bytes()).hexdigest(),
    'conditions': 'User-reported body supported, both wheels airborne; no ground balance claim',
    'wheel_order': ['right', 'left'], 'RUN_count': len(commands),
    'span_s': float(t[-1]), 'command_rate_hz': float((len(t)-1) / t[-1]),
    'command_interval_ms_min_median_p99_max': (np.percentile(dt, [0, 50, 99, 100])*1000).tolist(),
    'infer_ms_min_median_p99_max': np.percentile(infer, [0, 50, 99, 100]).tolist(),
    'source_sample_interval_ms_min_max': (np.percentile(np.diff(sample_t), [0,100])*1000).tolist(),
    'peak_abs_wheel_speed_rad_s': np.max(np.abs(speed), axis=0).tolist(),
    'peak_abs_wheel_speed_rpm': (np.max(np.abs(speed), axis=0)*60/(2*np.pi)).tolist(),
    'peak_abs_command_nm': np.max(np.abs(tau), axis=0).tolist(),
    'torque_saturation_count': int(np.any(np.abs(tau) >= 2.8-1e-5, axis=1).sum()),
    'pitch_min_max_deg': [float(pitch.min()), float(pitch.max())],
    'peak_abs_gyro_rad_s': np.max(np.abs(gyro), axis=0).tolist(),
    'peak_abs_acceleration_over_100ms_rad_s2': np.max(np.abs(accel100), axis=0).tolist(),
    'peak_abs_adjacent_command_step_nm': np.max(np.abs(step), axis=0).tolist(),
    'start': at(0), 'last_RUN': at(-1),
    'peak_speed': at(int(np.unravel_index(np.argmax(np.abs(speed)), speed.shape)[0])),
    'peak_command_step': at(int(np.unravel_index(np.argmax(np.abs(step)), step.shape)[0]+1)),
    'stop_observation_ms': (stop_end['host_monotonic_us']-stop_begin['host_monotonic_us'])/1000,
    'stop_result': stop_end, 'end_reason': end['exit_reason'], 'fault': end['fault'],
    'parser': end['parser'], 'final_status': end['snapshot']['status'],
    'final_readiness': end['snapshot']['readiness'],
    'one_second_samples': [at(int(np.searchsorted(t, v))) for v in np.arange(0, t[-1], 1)],
}
(ROOT / 'gyrofix-airtest-20261102-01-analysis.json').write_text(
    json.dumps(summary, indent=2, ensure_ascii=False)+'\n', encoding='utf-8')

plt.rcParams.update({'font.size': 9, 'axes.grid': True, 'grid.alpha': .22})
fig, axes = plt.subplots(4, 1, figsize=(12, 9), sharex=True, constrained_layout=True)
axes[0].plot(t, pitch, color='#9b4b16', label='Pitch (positive = nose down)')
axes[0].set_ylabel('Pitch (deg)')
other = axes[0].twinx()
other.plot(t, gyro[:, 1], color='#658fa3', alpha=.6, label='Body gyro Y')
other.set_ylabel('Gyro Y (rad/s)')
other.grid(False)
axes[1].plot(t, speed[:,0], label='Right', color='#376dc8')
axes[1].plot(t, speed[:,1], label='Left', color='#dc7a21')
axes[1].set_ylabel('Wheel speed (rad/s)')
axes[2].plot(t, tau[:,0], label='Right', color='#376dc8')
axes[2].plot(t, tau[:,1], label='Left', color='#dc7a21')
axes[2].set_ylabel('Requested torque (Nm)')
axes[3].plot(t[10:], accel100[:,0], label='Right', color='#376dc8')
axes[3].plot(t[10:], accel100[:,1], label='Left', color='#dc7a21')
axes[3].set_ylabel('100ms speed change\n(rad/s^2)')
axes[3].set_xlabel('Seconds from first RUN command')
for ax in axes:
    ax.axhline(0, color='black', lw=.6, alpha=.4)
    ax.legend(loc='upper left', ncol=2)
fig.suptitle('Gyrofix airborne test: 3380 RUN commands, body supported\n'
             'Raw body-frame feedback joined by exact command source; torque is requested, not measured', fontsize=12)
fig.savefig(ROOT/'gyrofix-airtest-20261102-01.png', dpi=160)
plt.close(fig)
fig, axes = plt.subplots(3, 1, figsize=(9, 5.5), sharex=True, constrained_layout=True)
axes[0].plot(t, pitch, color='#9b4b16')
axes[0].set_ylabel('Pitch (deg)')
for j, name, color in ((0, 'Right', '#376dc8'), (1, 'Left', '#dc7a21')):
    axes[1].plot(t, np.abs(speed[:,j])*60/(2*np.pi), label=name, color=color)
    axes[2].plot(t, np.abs(tau[:,j]), label=name, color=color)
axes[1].set_ylabel('Speed magnitude\n(output-shaft rpm)')
axes[2].set_ylabel('Torque magnitude\n(requested Nm)')
axes[2].set_xlabel('Seconds from first RUN command')
axes[1].legend(loc='upper left', ncol=2)
for ax in axes:
    ax.set_xlim(3.5,5.5)
    ax.axvline(4.36, color='gray', linestyle='--', alpha=.5)
    ax.axvline(5.0, color='gray', linestyle='--', alpha=.5)
fig.suptitle('First airborne acceleration: right wheel reaches about 450 rpm in 0.65 s',fontsize=11)
fig.savefig(ROOT/'gyrofix-airtest-20261102-01-startup.png',dpi=150)
plt.close(fig)
print(json.dumps({k:v for k,v in summary.items() if k!='one_second_samples'}, indent=2))
