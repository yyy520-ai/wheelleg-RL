"""Read-only figure generation for the final recorded balance attempt."""
import json
from pathlib import Path
import zipfile
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties

ROOT = Path(__file__).resolve().parent
with zipfile.ZipFile(ROOT / 'telemetry-balance-20261102-01.zip') as z:
    rows = [json.loads(line) for line in z.read('logs/ground.jsonl').splitlines()]
cmd = [r for r in rows if r['kind'] == 'command_sent' and r.get('mode') == 2 and r['cycle'] == 3]
stop = next(r for r in rows if r['kind'] == 'stop_begin' and r.get('reason') == 'ground_tilt_limit')
end = next(r for r in rows if r['kind'] == 'end')
fs = [r for r in rows if r['kind'] == 'full_state' and r['processing_status'] == 'accepted'
      and stop['host_monotonic_us'] - 3_000_000 <= r['host_receive_monotonic_us'] <= end['host_monotonic_us']]
cs = [r for r in cmd if r['host_monotonic_us'] >= stop['host_monotonic_us'] - 3_000_000]
t = np.array([(r['host_receive_monotonic_us'] - stop['host_monotonic_us']) / 1e6 for r in fs])
tc = np.array([(r['host_monotonic_us'] - stop['host_monotonic_us']) / 1e6 for r in cs])
pitch = np.rad2deg([r['full']['rpy_rad'][1] for r in fs])
gyro = np.rad2deg([r['full']['gyro_body_rad_s'][1] for r in fs])
velocity = np.array([r['full']['wheel_velocity_rad_s'] for r in fs]) * [-1, 1]
torque = np.array([r['wheel_torque_nm'] for r in cs]) * [-1, 1]
font_path = Path('C:/Windows/Fonts/msyh.ttc')
if font_path.exists():
    font = FontProperties(fname=str(font_path))
    plt.rcParams['font.family'] = font.get_name()
plt.rcParams.update({'axes.unicode_minus': False, 'font.size': 10, 'axes.spines.top': False,
                     'axes.spines.right': False, 'savefig.facecolor': 'white'})
fig, ax = plt.subplots(4, 1, figsize=(11.8, 10.1), sharex=True, constrained_layout=True)
fig.suptitle('最后一次自平衡：倾倒前 3 秒的 100 Hz 实测记录', fontsize=17, fontweight='bold')
ax[0].plot(t, pitch, color='#253b80', lw=1.8, label='俯仰角')
ax[0].axhline(20, color='#b33939', ls='--', lw=1, label='倾角停驱阈值 ±20°')
ax[0].axhline(-20, color='#b33939', ls='--', lw=1)
ax[0].set_ylabel('俯仰角（°）')
ax[0].set_ylim(-22, 29)
ax[0].legend(loc='upper left', fontsize=9)
ax[1].plot(t, gyro, color='#79509b', lw=1.5)
ax[1].set_ylabel('机体 Y 角速度\n（°/s）')
for i, label in enumerate(['右轮', '左轮']):
    color = ['#2874a6', '#d88227'][i]
    ax[2].plot(t, velocity[:, i], label=label, color=color, lw=1.6)
    ax[3].plot(tc, torque[:, i], label=label, color=color, lw=1.6)
ax[2].set_ylabel('统一前进方向的\n轮速（rad/s）')
ax[3].set_ylabel('统一前进方向的\n请求力矩（N·m）')
ax[2].legend(loc='upper left', ncol=2, fontsize=9)
ax[3].legend(loc='upper left', ncol=2, fontsize=9)
for a in ax:
    a.axvline(0, color='#b33939', lw=1.2, ls=':')
    a.axhline(0, color='#888888', lw=.65)
    a.grid(alpha=.2)
    a.set_xlim(-3, .045)
ax[3].set_xlabel('距倾角保护触发的时间（s）；0 为开始 STOP，约 19 ms 后确认停驱')
fig.text(.5, -.015, '左右轮绘图统一为机体前进方向：右轮原值取负、左轮原值不变。原始日志未改；请求力矩不是实测轴力矩。',
         ha='center', fontsize=9, color='#555555')
fig.savefig(ROOT / 'telemetry-balance-final-20261102.png', dpi=160, bbox_inches='tight')
plt.close(fig)
print(ROOT / 'telemetry-balance-final-20261102.png')
