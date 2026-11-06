# 2026-11-03 无试验时限、无倾角门槛的地面控制

发布 `ground-free-20261103-notilt-notimer` 根据用户明确要求“无时间和倾角限制的自由平衡测试”，取消上一版5秒到期STOP、启动10°门槛及运行20°倾角STOP。配置中的 `run_duration_s`、`startup_tilt_deg`、`running_tilt_deg` 均为 `null`，不是用很大的数值代替限制。

| 项目 | 当前行为 |
|---|---|
| 开始 | 先观察新的遥控双下，再物理左下右中；腿姿态及关节/轮速度满足原稳定条件后开始 |
| 试验计时 | 不设自动结束时间 |
| 倾角 | 不按机体倾角阻止启动或自动停驱 |
| 轮力矩 | 策略请求逐轮夹至±0.8 N·m，不加慢斜坡 |
| 轮速 | 任一轮绝对速度≥20 rad/s锁存STOP，约191 rpm；不是恒速控制 |
| 手动结束 | 遥控双下确认后STOP并退出本次程序，不自动再运行 |
| 通信/故障 | 保留30ms源有效期、失联、陈旧/无效观测、MCU故障、会话/标零变化等停止条件 |
| 控制契约 | 原四关节PD＋两轮v3策略，100Hz，v2/profile5/460800；下位机与权重不改 |

腿部就位门控仍为关节与站姿目标误差≤0.15rad、关节速度≤0.5rad/s、轮速≤1rad/s，并需原100ms稳定观察。取消倾角限制只涉及本上位机的姿态门槛，不会绕过MCU现有使能条件或改变IMU数据。姿态、轮速、原策略力矩、实际下发力矩均继续记录。

取消倾角STOP意味着机体倒下时本程序也不会单因倾倒自动停止；现场异常用遥控双下退出。原协议STOP同时撤掉腿PD和轮驱动，不能保持站姿。当前代码改动和软件检查不代表已验证持续自由平衡；上一轮仅5秒并有现场放松托持、自行纠偏的观察。

发布目录 `/home/robot/wheelleg/upper-ground-free-20261103-notilt-notimer`，固定入口 `/home/robot/wheelleg/ground-current/run_ground.sh`。临时系统服务 `wheelleg-ground` 的 `Restart=no`，无开机自启。模型/文件校验通过后切换入口，启动状态以最新部署证据为准。

日志轮速目标保持 `null`：策略输出的是力矩。`speed_control=overspeed_stop_only`，20rad/s是停驱阈值，存在通信和惯性越界，不能标作保证的物理限速。日志目录单文件100MiB、4个备份，保持原有轮转限制。

构建：

```powershell
.\.venv\Scripts\python.exe -m robot_link.make_ground_bundle --config robot_link/ground_trial_config.example.json --release-notes robot_link/GROUND_FREE_20261103.md --output outputs/upper-ground-free-20261103-notilt-notimer.zip
```
