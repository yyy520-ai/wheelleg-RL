# 轮足强化学习项目进度

## 2026-11-06 V5：四个髋关节接入 RL（仅仿真），待在电脑上训练

**基准已冻结**：`outputs/baselines/20261106-actuator-rand-wheel-only/`，内含 best/final 模型、ONNX、config、验收、部署包、实物分析，以及冻结时的 `wheelleg_rl`、`robot_interface`、`robot_link` 源码快照，`SHA256SUMS` 已校验通过。说明见其中的 `README.md`。

**接口设计**（`robot_interface/policy_spec_v5_legs.json`，schema `wheelleg_balance_v5_legs`）：
- 动作 6 维：两轮力矩，加四个髋关节的 PD 目标偏移，目标 = 站姿 + a[2:6] × 0.5 rad。PD 仍按 MC02 的方式在 1 kHz 运行（Kp 50，Kd 0.8，±3.5 N·m）。髋目标和轮力矩走同一条命令：在 MC02 生效的时刻一样（实测延迟），轮子侧的额外延迟随机化只作用于轮子。
- 选这种接口而不是让策略直接输出关节力矩，原因：MC02 上的本地 PD 和保护都保持不变；将来上实物时，COMMAND 帧只需要增加 4 个目标值。
- 观测 25 维 = V4 的 21 维 + 上一条命令的四个髋目标偏移（Pi 自己知道发了什么，不需要 MC02 回报）。
- 奖励：V4 原有各项不变，另加 −0.2·|a_hip|²，让腿在没有收益时保持站姿。动作变化惩罚 2.0 同样作用于髋。

**仿真里实测的髋目标范围**（用基准策略保持平衡，目标在 1 s 内斜坡到位）：
- 下蹲 `[+,-,+,-]`：0.5 rad 约 −31 mm，0.8 rad 约 −41 mm；到 1.0 rad 时髋力矩打满 3.5 N·m，倒下。
- 伸长 `[-,+,-,+]`：0.6 rad 约 +40 mm。
- 摆腿 `[+,+,-,-]`：两轮一起往后，0.3 rad 约 3 cm。
- 横滚 `[+,-,-,+]`：0.2 rad 没问题，0.5 rad 会碰地。
- 闭环误差在所有情况下都 ≤0.04 mm。动作满量程 0.5 rad，处于安全区间。

**验证**：
- V4 路径改完后，3 个回合的轨迹和改动前逐位相同。
- 用补零方式续训的 V5 策略（新增输入列和新增髋输出都为零）在 V5 环境里的轨迹和基准逐位相同。
- `warm_start` 用基准检查点的真实参数做过测试：轮动作差 0，髋输出 0，价值网络的新增列为 0。
- gymnasium `check_env` 通过。随机 6 维动作只会倒下，没有数值失败，闭环误差 ≤0.4 mm。
- 髋目标在下一步到达 MC02，观测里的回显正确。
- `test_observation`：12 项中 11 项通过；另 1 项要 onnx 包，工作区没有。

**探索噪声**：基准策略加上 std 0.135（log −2，SB3 默认）的髋噪声，8 回合里倒了 6 个；std 0.05 时全部撑满。所以 `--new-action-log-std` 默认是 −3.0。

**不能上实物**：
- MC02 的 COMMAND 帧没有髋目标字段，`PolicyRuntime` 会明确拒绝 V5，`export_policy` 也会在这一步报错。
- 上实物需要：下位机加 4 个目标字段、目标限幅、目标斜率限制。
- 仿真里的髋电机动力学没有辨识过（armature 0.0001，阻尼 0.05）。
- 轮系机械问题（8 Hz）仍然没解决。

**训练命令**（PowerShell）。先跑 1–3 分钟的冒烟测试，确认能跑通：

```powershell
.\.venv\Scripts\python.exe -m wheelleg_rl.train --legs --steps 8192 --envs 2 --seed 50 --learning-rate 5e-5 --resume outputs\baselines\20261106-actuator-rand-wheel-only\best_model.zip --run-dir outputs\wheelleg-ppo\smoke-v5-legs
```

确认启动时打印 `Warm start: 21 -> 25 inputs, 2 -> 6 actions` 且没有报错，就可以删掉 smoke 目录，跑正式训练（6.3M 步，约 45–50 分钟）：

```powershell
.\.venv\Scripts\python.exe -m wheelleg_rl.train --legs --steps 6291456 --envs 14 --seed 51 --learning-rate 5e-5 --resume outputs\baselines\20261106-actuator-rand-wheel-only\best_model.zip --run-dir outputs\wheelleg-ppo\20261106-v5-legs
```

训练完我会做的检查：基准那套 15 种条件，加上髋的使用量（偏移均值和最大值、机身高度变化），以及和基准逐项对比。如果策略基本不用腿，也是合理的结果，因为任务仍然是原地平衡。下一阶段可以加入高度或横滚指令，让腿有事可做。

## 2026-11-06 actuator-rand 第一次实物测试：8 Hz 极限环还在，原因指向机械

详见 `outputs/robot-link/ground-actuator-rand-20261106-01/ANALYSIS.md` 和 `analysis.png`。

- 运行 57.5 s，操作员双下正常停驱，无故障，IMU 没有掉数据。
- 振荡和 heading-v4 一样：8 Hz，力矩打满约 50%，俯仰峰峰值 2–4°。所以续训加的延迟、增益、间隙随机化没有效果。
- 已排除：
  - 延迟：采样到 MC02 生效中位 18 ms，电机侧 0–2 ms；
  - IMU 滞后；
  - 推理链路：日志重放误差 1e-6；
  - 机身俯仰动力学：8 Hz 处力矩到俯仰角速度，实物 0.85@−90°，仿真 0.88@−92°；
  - 地面接触参数、横滚偏置。
- 唯一明显的差异：电机测到的轮速和俯仰角速度之间，仿真里是刚性关系（比值约 4，相位 0°，1–14 Hz 平坦）；实物上比值随频率下降（8 Hz 3.4，14 Hz 1.9），并多出约 +20° 相位。左右轮、两次实测都一样。这破坏了策略里"陀螺项和轮速项互相抵消"的结构，使 8 Hz 处等效增益变成 1.5–3 倍。
- 判断：电机转子（测速点）到地面之间有不刚的环节，候选是减速箱间隙/弹性、轮毂松动、被动关节旷量、轮胎柔性。在仿真里把减速箱改成 20 N·m/rad 的扭簧，能复现幅值下降和打满极限环，但复现不出相位。
- 建议先做机械检查：堵轮测空程、检查轮毂和被动关节旷量、架空正弦响应。

## 2026-11-06 20261106-actuator-rand 训练完成，best_model 验收通过

用时 1808 s，4.19M 步。训练中的验证在约 1.25M 步以后打满比例一直是 0。best 在 3,997,700 步。详见 `outputs/wheelleg-ppo/20261106-actuator-rand/acceptance/CHECK_20261106.md`。

- best 在 15 种条件 × 30 回合下全部合格。基准条件：俯仰 RMS 0.22°，漂移 0.067 m，航向最大 3.3°，打满 0。+10 ms、+15 ms、+20 ms、+8 ms 增益 1.25 这些条件下打满也都是 0，俯仰 RMS ≤0.62°。最坏角（+15 ms，增益 1.25，间隙 1.5°）打满 17%，仍然合格；heading-v4 在同一条件下 29/30 倾倒。
- heading-v4 会出现振荡的 +10 ms（打满 34%）和 +8 ms 增益 1.25（打满 43%），新策略都是 0。
- 遗留问题：恒定延迟为 0、11–12 ms、21 ms 时，力矩会出现 50 Hz、22 Hz、14 Hz 的高频抖动。heading-v4 也一样，不是新问题。实物主要是 16–17 ms，落在安静区间。下一轮建议加"每回合固定延迟"模式。传感器噪声也还没建模。
- final_model 和 best 基本一样，部署用 best。

**已导出并打包**：ONNX 在 Windows 上导出，SHA256 `ea51e05b…72b4`；ONNX 闭环 30/30，和 PyTorch 的最大差 1.2e-7，和 numpy 版前向差 4.2e-7。spec 和 heading-v4 完全相同，`37e8b00d…`。

部署包 `outputs/upper-ground-actuator-rand-20261106.zip`（27 个文件），配置 `robot_link/ground_config.actuator-rand.json`，说明 `robot_link/GROUND_ACTUATOR_RAND_20261106.md`。和 heading-v4 包比，只有 ONNX、配置、说明三个文件不同，另外 `check_run_v2.py` 修了一处。工作区里 `--validate-only` 和 4 项离线检查都通过。

顺带修了 `check_run_v2.py`：它的 FakeRuntime 缺少 `n` 属性。V4 改动之后 `serve_full` 预热要用 `runtime.n`，所以这项检查一直以 AttributeError 失败。已部署的 heading-v4 包里那份也是这样，被测代码本身没有问题。

**已部署到 Pi**：解压到 `/home/robot/wheelleg/upper-ground-actuator-rand-20261106`，27 个文件哈希一致，`--validate-only` 和 4 项离线检查都通过。`ground-current` 已从 heading-v4 切到新版本，旧目录保留。部署时 Pi 上没有在跑的 ground_control，`/dev/ttyUSB0` 存在，没有打开串口，也没有发任何命令。部署记录见 `outputs/robot-link/ground-actuator-rand-deployment-20261106.json`。还没做实物测试。

## 2026-11-06 执行器随机化 + 动作平滑惩罚，待在电脑上续训

**先在仿真里复现实物的极限环**（heading-v4 部署的 ONNX，实测摩擦 + 实测延迟，去掉前 2 s；实物同口径：7.0 Hz、打满 56%、俯仰 5–95% 峰峰 3.0°、轮速 RMS 2.4、动作变化² 0.063）：

| 额外条件 | 主频 | 打满 | 俯仰峰峰 | 轮速 RMS |
|---|---|---|---|---|
| 无（原全开） | — | 0% | 0.1° | 0.25 |
| +5 ms | 2.5 Hz | 0% | 1.0° | 0.6 |
| +8 ms | ~3 Hz | 0% | 1.3° | 0.8 |
| +10 ms | 6.0 Hz | 34% | 3.0° | 2.8 |
| +15 ms | 4.8 Hz | 52% | 4.8° | 3.8 |
| +8 ms，力矩增益 1.25 | 6.3 Hz | 44% | 3.5° | 3.5 |
| 间隙 1–2°（有摩擦） | 1–2.5 Hz | 0% | ≤1.1° | ≤0.6 |
| 力矩增益 1.25 | 2–4 Hz | 0% | 0.7° | 0.5 |

结论：只要在实测延迟之外再多约 8–10 ms，或者再加上力矩偏大，现有策略就会进入和实物几乎一样的打满极限环，说明它的延迟裕度很小。间隙和增益单独影响不大，叠加延迟后会加重。

**改动**（默认值都是关闭的，旧结果可复算；train.py 默认打开）：
- `env.py`：`extra_delay_ms`（每回合在 MC02 生效之后再加的电机侧延迟，观测里的"上一时刻力矩"仍是 MC02 回报的那个值）、`wheel_torque_gain`（每回合每轮实际/命令力矩比）、`wheel_backlash_deg`（每回合每轮减速箱间隙）、`action_rate_penalty`（原来固定 0.02）。step info 新增 `motor_wheel_torque_nm`。
- 新文件 `wheel_backlash.py`：力矩换向时，转子（惯量 0.0044）要先自己转过间隙，这段时间轮子收不到电机力矩。1° 间隙、0.4 N·m 时空程约 20 ms，和理论值一致。
- `evaluate.py`：新增三个随机化参数，并统计打满比例 `torque_saturation_fraction` 和动作变化² `mean_action_rate_sq`（都去掉前 2 s）。
- `train.py`：默认额外延迟 0–15 ms、增益 0.8–1.25、间隙 0–1.5°、动作变化惩罚 2.0（极限环时每步约扣 0.03–0.13，平稳时约 0.002）。定期验证用同样的随机范围（固定种子）。best 的选择顺序改为：合格率 → 撑满率 → 打满比例低 → 回报。

**现有策略在训练随机范围下的基线**（8 回合）：全部合格，但打满平均 26%、最高 49%，动作变化² 0.012。新策略的目标是在这些条件下打满接近 0。

**训练命令**（PowerShell，从 heading-v4 best 续训，约 28 分钟）：

```powershell
.\.venv\Scripts\python.exe -m wheelleg_rl.train --steps 4194304 --envs 14 --seed 41 --learning-rate 5e-5 --resume outputs\wheelleg-ppo\20261106-heading-v4\best_model.zip --run-dir outputs\wheelleg-ppo\20261106-actuator-rand
```

Linux 工作区没装 torch（下载太慢），所以没跑 PPO 冒烟训练。已用 ONNX 跑通 env/evaluate，也用桩模块把 train.py 跑到创建并行环境之前（config、源码拷贝、零力矩基线都正常）。没有考虑传感器噪声：实物动作变化² 是 0.063，比仿真极限环的 0.02–0.03 还高，噪声可能也有影响，留到下一步。

## 2026-11-06 heading-v4 首次实物自由平衡：40.7 s，IMU 掉数据后停驱

日志已拷到 `outputs/robot-link/ground-heading-v4-20261106-01/`（`ground.jsonl`、`check.jsonl`、`plot.png`）。Pi 上一共启动了 3 次：第 1 次在等待阶段 USB 串口掉线；第 2 次是操作员双下退出，没有进入 RUN；第 3 次是本次结果。

- RUN 4071 条命令，跨度 40.70 s，周期中位 10.0 ms（最大 13 ms），推理中位 0.41 ms；CRC 和帧头错误都是 0。
- **结束原因**：40.71 s 时 MC02 回报的四元数变成全 0，`imu_age` 从 0 涨到 25 ms，flags 由 63 变为 52，上位机按 `invalid_quaternion` 停驱，STOP 已确认。这是 IMU 数据断了，不是策略或保护阈值触发的。和第 1 次的 USB 掉线一样，属于硬件或链路问题，需要排查。
- **起步**：第一条 RUN 时俯仰是 −16.4°（倾角门槛已取消）。约 1 s 拉回到 ±1° 以内，后退约 0.14 m，航向偏到 −4.5° 后 3 s 内回正。
- **10–30 s 稳态**：俯仰均值 −0.3°，在 −2.2 ~ +1.9° 之间；航向保持在 ±1° 以内，没有漂移（轮子行程在这段几乎不变，约 −0.11 m）。和 11-03 的旧策略（±5° 往返、8 s 碰到场地边缘）相比，平衡、航向、位置三项都好很多。34–40 s 有三次约 5° 的小扰动，都拉回来了。
- **主要问题：7 Hz 极限环，力矩打满**。俯仰和轮速有 6.95 Hz 的主频振荡，俯仰峰峰值约 4°，轮速约 ±4 rad/s。两轮力矩几乎是 ±0.8 来回切（全程 64% 的时间打满上限，原始策略输出峰值 2.2–2.8 N·m），每秒换向约 14 次。这对减速箱和电机不友好。
- **和仿真对比**（heading-v4 best，去掉前 2 s）：全开条件下打满 0%，|力矩| 均值 0.14，俯仰峰峰值约 1.2°；无摩擦加延迟条件下是 7.5 Hz、打满 2–5%、|力矩| 0.36–0.42、峰峰值约 1.9°。实物的频率和"无摩擦 + 延迟"一样，但幅度更大，打满比例高很多。说明实物上轮子一直在转、基本不粘住，环路的等效增益或滞后比仿真更大。可能的原因有实际延迟比 17 ms 长（例如 C620 电流环、CAN 发送时机）、减速箱回程间隙、力矩系数偏差等，都还没验证。

**下一步建议**：在仿真里加大延迟的随机范围（例如额外 0–15 ms）、加入减速箱间隙和力矩增益随机化，再提高动作变化惩罚，然后续训，目标是在这些条件下也不出现力矩打满的极限环。IMU 掉数据和 USB 掉线需要单独排查。

## 2026-11-06 已部署 ground-heading-v4-20261106 到 Pi（未做实物测试）

- 部署包是 `outputs/upper-ground-heading-v4-20261106.zip`。Pi 上解压到 `/home/robot/wheelleg/upper-ground-heading-v4-20261106`，`ground-current` 已改为指向它。部署记录见 `outputs/robot-link/ground-heading-v4-deployment-20261106.json`。
- 运行参数和 11-03 的 ground-free 版相同（`ground_trial` 模式）：力矩上限 0.8 N·m，轮速达到 20 rad/s 就停。
- 已在 Pi 上做的检查：
  - 27 个文件的哈希全部一致；
  - `--validate-only` 通过，21 维 ONNX 能正常加载；
  - 4 项离线检查通过；
  - 拿 11-03 实物日志的 800 帧回放，算观测加推理中位 0.24 ms、最长 0.77 ms；
  - 只读串口检查：链路正常，FULL 帧约 100 Hz。当时遥控没开，关节也没准备好，没有发任何命令。
- 日志：沿用原有的 `logs/ground.jsonl`（每帧状态和每条命令都记，100 MB 轮转，保留 4 个备份），没有新加。
- 更正上一条结论：实物"打滑严重"的说法是错的。模型里两轮是镜像安装的，转向对应的是 w1+w2，不是 w1−w2。按 w1+w2 重新算：实物偏航角速度/(w1+w2) 为 −7.42 °/rad（相关系数 −0.89），仿真是 −7.81 °/rad，几何计算值是 7.83 °/rad。实物和仿真一致，没有明显打滑。

## 2026-11-06 20261106-heading-v4 训练完成，best_model 检查通过

best_model（1.77M 步）在 6 种条件下都是 30/30 合格，包括全开、摩擦随机 ±25%、无延迟、无摩擦、仅惯量、初始俯仰 ±6°。漂移最大 0.15 m，航向最大 10.9°，俯仰 RMS 0.22–0.58°。无摩擦时的极限环也基本消失：前后晃峰峰值约 2°，力矩打满的时间不到 5%。详见 `outputs/wheelleg-ppo/20261106-heading-v4/acceptance/CHECK_20261106.md`。final_model 的航向最大 13.7°，比 best 差，部署用 best。下一步：导出 ONNX → 打地面包 → 部署 Pi，做实物测试。

## 2026-11-06 V4：观测加入航向和轮子行程，待训练

**新观测 `wheelleg_balance_motor_directions_v4_heading`（21 维）** = V3 的 18 维 + `heading_rad`（缩放 1）+ 左右轮行程 `wheel_travel_rad`（缩放 0.1）。两者都从本次控制周期第一帧开始算：
- 航向 = 四元数偏航角的变化量（做了解缠绕）。11-03 实物日志里，四元数偏航和陀螺积分在 10 s 内相差不到 0.2°，所以直接用四元数就行。
- 轮子行程 = MC02 回报的轮速按 MCU `sample_time_us` 积分（uint32 回绕已处理）。
- 计算放在 `robot_interface/observation.py` 的 `HeadingTracker` 里，仿真和 Pi 用的是同一份代码。仿真在 `reset` 时清零；Pi 上在 `full_v2.FullMonitor.prepare` 里，第一条 RUN 发出之前清零，所以每个控制周期都从 0 开始。
- 规格文件是新的 `robot_interface/policy_spec_v4_heading.json`，`env.py` 的默认 spec 已经切到它。旧的 `policy_spec.json` 和旧的 run 不受影响，各 run 用的都是自己目录里拷贝的那份 spec。

**奖励**：`env.py` 新增 `heading_penalty`（−k·航向²，单位 rad）和 `drift_penalty`（−k·漂移²，单位 m）。env 默认值是 0 和 0.05，和以前完全一样；`train.py` 默认两者都是 1.0。偏航 30° 时每步约扣 0.27，单步基础奖励约 3。

**续训**：`train.py --resume` 可以接 18 维的旧检查点：把旧网络拷到 21 维的新网络里，新增的 3 列输入权重设为 0，所以刚开始的行为和旧策略完全一样（已验证：动作和价值的差都是 0）。

**其他改动**：`PolicyRuntime` 按 schema 检查输入是 18 维还是 21 维；`full_v2` 和 `ground_control` 接受 V3/V4；`export_policy.py` 支持 `--checkpoint`，闭环检查时按 run 的 config 打开摩擦、惯量、延迟（以前是在全关的仿真里检查）。

**检查**：`test_observation` 12 项、`check_full_v2`、`check_run_v2`、`check_ground`、`check_env`、`check_wheel_friction` 都通过。仿真里观测到的航向和真实偏航误差为 0；轮子行程和关节角的差约 0.09 rad，来自 1 ms 物理步积分，可以接受。2048 步冒烟训练 → 导出 ONNX → `ground_control.load_runtime` 加载 21 维策略 → `infer_sample.py`，全链路跑通。

**训练命令**（PowerShell，从 final_model 续训；final 的俯仰和漂移最好，只差航向）：

```powershell
.\.venv\Scripts\python.exe -m wheelleg_rl.train --steps 3145728 --envs 14 --seed 31 --learning-rate 5e-5 --resume outputs\wheelleg-ppo\20261106-friction-armature-delay\final_model.zip --run-dir outputs\wheelleg-ppo\20261106-heading-v4
```

训练完按 11-06 验收的那套条件（7 种 × 30 回合）复核 best 和 final 两个检查点。

## 2026-11-06 验收：20261106-friction-armature-delay 不通过，不部署

详见 `outputs/wheelleg-ppo/20261106-friction-armature-delay/acceptance/ACCEPTANCE_20261106.md`（每种条件 30 回合）。

- **best_model**（196k 步）：全开条件下合格 100%，但漂移 0.23–0.27 m，离上限很近，而且一直朝一个方向爬。摩擦随机 ±25% 时合格率降到 67%；去掉延迟后是 0%（30 个全部航向 ~20°）；去掉摩擦后出现 5 Hz、±2.5° 的极限环，30% 时间力矩打满。
- **final_model**（3.1M 步）：俯仰 RMS 0.26°，漂移 0.13 m，都更好；但航向偏差 25° 均值、最大 57–96°，合格率只有 40%。
- 两者在无惯量的旧仿真里 0.1 s 内都会轮速超限，这是预期内的，不算问题。
- **根本原因**：18 维观测里没有航向角和轮子位置，MLP 也没有记忆，所以策略只能压低偏航角速度，修正不了累计的航向偏差和漂移。交接文档第 2 步说的"加累计航向惩罚"在现有观测下学不会。要解决，要么把航向（和位置）放进观测，要么在策略外面加一个航向外环。

## 2026-11-06 当前：从实机日志测出控制延迟约 16 ms，加入仿真后复现前后往返

**延迟怎么测的**：MC02 每帧状态都回报当前生效的轮力矩（`previous_wheel_torque_nm`）和这条命令已生效多久（`wheel_command_age_ms`）。每条命令带着它所依据的源状态采样时间（`reference_sample_us`）。所以"源状态采样 → 这条命令在 MCU 上生效"可以全部在 MCU 时钟上算，不受 Pi 与 MCU 时钟不同步的影响。用了 11-03 自由平衡（833 条命令）和 11-02 window20（500 条命令），共匹配 1225 条：

- 采样到力矩生效：中位 16 ms、平均 15.2 ms；16 ms 占 70%，14–15 ms 占 19%，11 ms 占 8.5%，零星 6/10/13/21 ms
- Pi 从收到状态到发出命令：0.7 ms；IMU / 轮速数据年龄 0–1 ms
- 两次运行结果一致。分布存在 `wheelleg_rl/control_delay_20261106.json`

**仿真实现**（`env.py` 新增 `control_delay`：none/measured）：每一步从实测分布里抽一个延迟，再加 1 ms 电机电流环响应（这 1 ms 是估计值，没有实测），命令到点才生效，在此之前沿用上一条。较新的命令先到时，会作废还在途中的旧命令。观测里的"上一时刻力矩"改为采样那一刻实际生效的力矩，和 MC02 回报一致。动作平滑惩罚仍然用策略自己上一步的动作。env 默认 none，旧结果可复算；`train.py` 默认 measured；`evaluate.py` 新增 `--control-delay`。

**效果**（每种 4 回合，力矩上限 0.8，惯量 0.0044）：

| 策略 | 摩擦 | 延迟 | 结果 | 俯仰 | 轮速 RMS / 峰值 |
|---|---|---|---|---|---|
| 当前部署 20261102-body-gyro-v3 | 无 | 有 | 10 s 平稳 | RMS 0.2° | 0.2 / 1.5 rad/s |
| 当前部署 | 实测 | 有 | 约 6.2 s 跑出 1 m，偏航约 38° | 0.4–0.5° | 4.4 / 5.4 |
| 上一轮 20261106-wheel-friction | 实测 | 无 | 10 s 平稳 | 约 0.2° | 小 |
| 上一轮 20261106-wheel-friction | 实测 | 有 | 10 s，**持续前后往返** | **−4.8 ~ +4.4°，RMS 2.8°** | **4.7 / 8.0** |
| 实物 11-03（部署策略） | — | — | 8.3 s 前后往返，碰到场地边缘 | −5.5 ~ +3.8°，RMS 2.2° | 右 4.0 / 12.0，左 2.4 / 8.0 |

单有延迟不会让策略失稳；摩擦加延迟会产生和实物同一量级的前后往返。也就是说，静摩擦、轮系惯量、约 16 ms 延迟三项都要加进仿真才够拟真。部署策略在仿真里是直接跑走，实物上是往返后撞边，两者形态不完全一样，可能和实物 1–3° 的 roll 偏置、腿部 PD 差异等尚未建模的因素有关。

下一轮训练三项全开，从 `20261106-wheel-friction` 续训：

```powershell
.\.venv\Scripts\python.exe -m wheelleg_rl.train --steps 3145728 --envs 14 --seed 23 --learning-rate 5e-5 --resume outputs\wheelleg-ppo\20261106-wheel-friction\best_model.zip --run-dir outputs\wheelleg-ppo\20261106-friction-armature-delay
```

（默认就是 random 摩擦、0.8 N·m、armature 0.0044、measured 延迟，并全部写入 config；1024 步冒烟训练已跑通。）上一条记录里建议的 `20261106-wheel-friction-armature` 不再需要，被这一轮取代。

## 2026-11-06 当前：带摩擦训练完成；发现仿真轮惯量小约 60 倍，已加参数待重训

用户电脑（Ryzen 9 7940HX，16 核 32 线程，31 GB）用 14 个环境完成 `outputs/wheelleg-ppo/20261106-wheel-friction`：从 `20261102-body-gyro-v3` 续训 2,097,152 步，用时 838 s，random 摩擦 + 0.8 N·m 上限。最佳检查点为 1,572,872 步。

最终验收（30 回合，实测摩擦，上限 0.8）：撑满 10 s 100%，合格 46.7%，平均最大漂移 0.125 m（最大 0.22），俯仰 RMS 0.19°。不合格的全部是航向偏差（平均 37.8°，最大 84.8°），没有一个是漂移超限。旧策略在同样条件下是 0% / 1 m 跑出。

问题：
- **不带摩擦时新策略不稳**：20 回合中 17 个在 0.07 s 内轮速超过 100 rad/s 而终止。原因是仿真轮子惯量太小：模型里轮子只有 CAD 轮体 7.5e-5 kg·m²，轮关节 `armature=0`。用 11-05 架空日志里起转后的角加速度估算，实物每个轮的等效惯量约 0.0045 kg·m²（右 14 次中位 0.00452，左 6 次中位 0.0047），和 M3508 转子经 19:1 减速折算到输出轴的量级一致，约为仿真的 60 倍。仿真里 0.1 N·m 就能在 10 ms 内把轮子带到 15 rad/s，策略学到的是"无惯量轮子"上的打法。
- 临时把轮关节 armature 设成 0.0044 复核（各 4 回合）：新策略无摩擦也能撑满 10 s，实测摩擦下航向偏差约 20°；旧策略带摩擦仍然 1 m 跑出。实物的 ±5° 前后往返在仿真里仍未出现，延迟还没建模。

已改：`env.py` / `evaluate.py` / `train.py` 新增 `wheel_armature`（`--wheel-armature`）。env 默认 None，即保持 MJCF 原值，旧结果可复算；train 默认 0.0044，并写入 config。尚未用新惯量重训，部署包没有改。

建议用正确的惯量重训一轮，从本次最佳检查点续训：

```powershell
.\.venv\Scripts\python.exe -m wheelleg_rl.train --steps 2097152 --envs 14 --seed 22 --learning-rate 5e-5 --resume outputs\wheelleg-ppo\20261106-wheel-friction\best_model.zip --run-dir outputs\wheelleg-ppo\20261106-wheel-friction-armature
```

结果文件：`outputs/wheel-friction-sim/new-policy-*.json`、`new-policy-trace.png`。

## 2026-11-06 当前：仿真加入实测轮摩擦，旧策略复现失控，待在电脑上启动带摩擦训练

依据 2026-11-05 架空摩擦测试（`outputs/robot-link/FRICTION_RESULTS_20261105.md`，02/03 两次完整测试）修改仿真：

- 新增 `wheelleg_rl/wheel_friction.py` 和参数文件 `wheelleg_rl/wheel_friction_20261105.json`（由两次测试的分析结果生成）。每个轮子有"粘住/转动"两个状态：粘住时 `dof_frictionloss` = 起转力矩，每次重新粘住都从该轮 32 个实测起转值里重新抽一个，代替随转角变化；转动时 = 分方向的动摩擦，另加分方向的粘滞力矩。|轮速|>0.1 rad/s 判为起转，<0.02 rad/s 判为重新粘住。
- 轮关节摩擦约束改硬（solref 0.002、solimp 0.99/0.999）。默认的软约束下，轮子很轻，"粘住"时 0.1 N·m 就能把轮子带到 >10 rad/s，等于没有静摩擦。
- `env.py` 新增 `wheel_friction`（none/measured/random，random 为每回合每轮各项 ±25% 缩放）和 `wheel_torque_cap_nm`（与实物地面模式一样逐轮夹到 ±0.8 N·m；动作缩放仍为 2.8，部署接口不变）。默认 none/2.8，旧结果可复算。step info 新增轮速、粘住状态、起转事件。
- `evaluate.py` 新增 `--wheel-friction`、`--wheel-torque-cap`，并统计起转次数、起转时倾角、结束原因。`train.py` 默认带摩擦训练（random，0.8 N·m 上限），定期验证和最终验收用 measured；配置写入 `config.json`，参数文件随源码一起拷进运行目录。
- 新增离线检查 `python -m wheelleg_rl.check_wheel_friction`：无重力架空复现台架测试，四个方向的起转力矩误差 <0.03 N·m，恒力矩稳态转速与拟合值一致，70% 起转力矩下"粘住"轮速 <0.04 rad/s，已通过。

**复现结果**（当前部署策略 `20261102-body-gyro-v3`，20 回合，种子 10000，初始俯仰 ±3°，结果在 `outputs/wheel-friction-sim/`）：

| 情况 | 10 s 存活 | 合格 | 平均存活 | 平均最大漂移 | 平均最大航向偏差 | 结束原因 |
|---|---|---|---|---|---|---|
| 无摩擦，上限 2.8 | 100% | 100% | 10.0 s | 0.06 m | 3.0° | 全部到时 |
| 无摩擦，上限 0.8 | 100% | 100% | 10.0 s | 0.06 m | 3.0° | 全部到时 |
| 实测摩擦，上限 0.8 | 0% | 0% | 6.4 s | 1.00 m | 39.5° | 20/20 超出 1 m 行程 |
| 随机摩擦，上限 0.8 | 0% | 0% | 6.4 s | 1.00 m | 38.8° | 20/20 超出 1 m 行程 |

只把力矩上限夹到 0.8 N·m 不影响旧策略；加上摩擦后全部失败。典型过程（`old-policy-trace.png`）：开局轮子粘住，策略力矩上升到约 0.26 N·m 才起转，轮速在约 40 ms 内从 0.04 跳到 1.1 rad/s；之后两轮一直不再停下，策略持续输出约等于动摩擦的力矩（右 -0.085、左 +0.21 N·m），机体带着小倾角匀速跑远。左轮阻力约为右轮 3 倍，所以同时偏航约 40°。这复现了"不到一定力矩不动、一起转就收不住"和偏航；实物 11-03 的 ±5° 前后往返在仿真里还没有出现，可能和仿真轮系惯量偏小（轮关节 armature=0，未计电机转子折算惯量）及通信延迟有关，尚未建模。

流水线验证：在 Linux 工作区从 `20261102-body-gyro-v3/best_model.zip` 带摩擦续训 2048 步（2 进程）完整跑通，config 记录正确，最终验收用 measured 摩擦。这只是冒烟测试，没有保留运行目录。工作区单次命令约 3 分钟上限，且只有 2 核，正式训练需要在用户电脑上启动：

```powershell
.\.venv\Scripts\python.exe -m wheelleg_rl.train --steps 2097152 --envs 8 --seed 21 --learning-rate 5e-5 --resume outputs\wheelleg-ppo\20261102-body-gyro-v3\best_model.zip --run-dir outputs\wheelleg-ppo\20261106-wheel-friction
```

尚未训练出带摩擦的策略，也未改部署包或实物参数。

## 2026-11-03 当前补充：用户更换过左轮，主观感觉左轮阻力更大

用户问左右是否配置起转力矩，说明此前机械维修时更换过左侧轮子，随后补充“感觉左轮阻尼大点”。当前上位机只有固定策略独立输出两轮力矩，再各自夹至±0.8N·m；没有独立起转boost、最小启动力矩或左右摩擦补偿，不做在线参数学习。两侧上限相同，实际请求不要求相同。最近自由试验首帧右−0.34795/左+0.28672N·m；t0.18～1.65s左请求中位+0.29254N·m且几乎零速，右请求中位−0.15967N·m且速度−1.69～−0.56rad/s。t4.13～4.43s左请求中位−0.46141N·m近零速，右+0.25243N·m已转；这些只是请求，不是实测输出力矩或独立静摩擦标定，接地负载也可能影响结果。

用户随后明确“只换了电机，没换减速箱，同型号电机”。因此不是已确认的轮径/减速比变化，名义转速/力矩换算暂不需改；同型号新电机及重新装配仍可能改变低速起转阻力，旧探测数字不能直接当作当前固定起转参数。下位机只读核对：两轮共用3330.0813电流码/N·m系数，力矩限幅后线性换算并整数截断，无独立起转增益、最小电流或静摩擦补偿。参考 Algorithm/Inc/wheel_torque.h、Algorithm/wheel_torque.c；历史力矩是量化命令，不是实测轴力矩。若后续做补偿需按当前左右轮及正反方向测定，不可直接给两边相同固定kick。当前不添加起转冲击、不改代码或重新启用输出。

## 2026-11-03 当前：自由试验8.32秒后USB掉线退出，恢复只读确认当前OFF

用户随后明确“碰到场地边缘了”，并确认“已双下，两轮已停止驱动”。因此边界是实际场地接触，并非软件角度或速度保护；精确碰撞时刻尚未知，不能将接触后的反弹和加速度突变全部归因闭环振荡，也不能由该受干扰片段验收自由平衡。USB重枚举事实不变，但是否因碰撞拉扯线材导致尚无证据。现场停驱确认与后续只读OFF/轮速0一致。仅补充分析记录，没有改参数或重启。

用户报告“前后撞边界保护，最后好像超速停驱”，要求查日志。实际833条RUN跨度8.319990秒、100.0001Hz；推理中位0.376ms/P95 0.395ms/最大0.788ms，命令间隔最大12.336ms，CRC/header/partial错误0。退出是SerialException（设备可读但无数据）；STOP尝试write EIO失败，packet_written=false、outputs_disabled_observed=false，不能将0.061ms尝试耗时写成停驱确认时延。内核在单调时间13429.482292s明确记录CH341 USB disconnect，13429.976008s重新挂ttyUSB0，重枚举间隔0.493716秒；确认是USB掉线，不是20rad/s保护触发。供电标志查询throttled=0x0，但不能排除连接/局部供电/干扰等物理原因。

RUN期间pitch−5.536～+3.793°，末+0.214°，有前后往返且后段轮速增大；峰右11.970rad/s(114.3rpm)、左7.989rad/s(76.3rpm)，均未达到20rad/s。原策略峰右1.114/左0.810N·m，实际0.8cap仅影响最后7.959～8.179s的10帧，不能解释此前全部往返。左轮t0.180～1.649s约1.47s近零，而右轮仍−1.69～−0.56rad/s；另t4.129～4.429s约0.30s左近零右仍转；相关反馈age≤1ms、有效且使能正常。末7.95～8.20s横滚、多轴gyro和加速度模长突变（峰约15.07m/s²），可能混入接触/碰撞或人为作用，尚待用户解释“边界”是否实际机械接触，不能全部归因控制振荡或直接诊断机械故障。

已告知用户先遥控双下，并询问现场是否停止驱动。串口重新出现后执行一次2秒check-only：162 FULL、17 STATUS、解析错误0，RUN/TEST/STOP/推理全0；确认当前MCU OFF、遥控在线、腿轮输出关闭、两轮速度0、标零15/zero1有效，无故障。上位机服务MainPID0/failed/Restart=no，没有重启输出。恢复后状态只能证明现在停驱，不能补证断线瞬间。源码只读核对：30ms源命令到期会清轮输出并请求零电流，单独上位机断连不撤掉腿PD；2500ms链路超时清session也不自动整组OFF，不修改下位机。

文件前缀 `outputs/robot-link/ground-free-20261103-01`：原始`.zip`、`-analysis.json`、`-motion-audit.json`、`-plot.png`、内核`-kernel.txt`、`-postcheck.zip`和`-postcheck-summary.json`。本轮只分析并确认当前状态，无控制参数或固件修改。尚未验证稳定自由平衡；优先处理USB链路可靠性，再结合左右起转/接地受力判断运动问题，不应将此次退出误诊成需要继续放宽超速保护。

## 2026-11-03 历史：按用户明确要求取消试验时限和倾角门槛

用户要求“无时间和倾角限制的自由平衡测试”。已发布 `ground-free-20261103-notilt-notimer`：`run_duration_s`、`startup_tilt_deg`、`running_tilt_deg`均设None，取消5秒到期以及上位机的启动/运行倾角门槛，没有父类隐含10°/20°残留。仍保留原腿就位/关节与轮速度稳定条件、0.8N·m力矩cap、20rad/s独立轮速STOP、100Hz、TTL30ms，以及双下/失联/无效数据/硬件故障等停驱。正常双下后本次程序退出，不自动再次运行。模型、方向、PD、协议及下位机不改；用户选择自由测试，不再重复询问此前支撑确认。

定向检查通过：新鲜大倾角可启动并超过5秒持续输出，三项禁用字段为None；旧10°/20°/5秒可选配置仍可检查，超速锁存/双下/TTL/通信CRC/硬件故障STOP保留。包 `outputs/upper-ground-free-20261103-notilt-notimer.zip` SHA256 `8e82c4d9a7be7ad9e77223d39c8f10ca58f7c853eb32f49b3f72d7cfdd6ce86a`，Pi同名目录27文件及模型加载/暖机通过，ground-current已切换。实际变化仅ground_trial及其定向检查、发布配置、说明。服务PID2136、active/running、Restart=no；启动快照WAIT_OFF、遥控离线、reference15/zero1有效、MCU OFF、腿轮关闭、轮速均0、RUN0。持续日志开启，用户打开遥控先双下→左下右中后开始，结束自行双下。已告知倾倒不会单因角度自动停驱；本轮自由平衡尚未执行/验收。说明 `robot_link/GROUND_FREE_20261103.md`，证据 `outputs/robot-link/ground-free-deployment-20261103.json`。

## 2026-11-02 历史：window20地面短测完整运行5秒，正常到期停驱

用户完成试验并要求查看日志。本轮500条RUN均可精确匹配源FULL，命令跨度4.990553s、首RUN至STOP5.000033s，99.9889Hz；推理中位0.374ms/P95 0.393ms/最大0.778ms，命令最大间隔11.502ms。正常 `ground_trial_duration_complete`，fault=false，无倾角/速度/通信保护触发，CRC/header/partial错误0；STOP11.024ms确认腿轮输出关闭，服务MainPID0/inactive/dead/Restart=no。

RUN源反馈pitch−3.444～−1.010°、末−2.326°；roll2.225～2.469°。前约4秒轮基本不动，末段随后倾加大起转，右轮峰3.157rad/s(30.15rpm)、左1.472rad/s(14.06rpm)。原策略和线包力矩峰右0.4394/左0.4761N·m，0.8cap一次也未触发；500条源FULL中498条已有轮使能、全部腿使能。未见先前连续增幅摆动和轮速爆涨；左右镜像方向对应同向后退，末段左轮请求更大而速度更低，t4.090～4.281s左轮短暂近零0.191s而右仍为1.254～2.165rad/s，左轮反馈age≤1ms、有效且使能正常，不能直接诊断机械故障。

原始归档、量化分析和三联曲线：`outputs/robot-link/ground-trial-window20-20261102-01.zip`、同名`-analysis.json`、同名`-plot.png`。独立代理姿态/左右响应复核为同名`-motion-audit.json`。用户随后确认“曾放松托持，机体有自行纠偏”，与末段后倾减小相符，已有一次现场自行纠偏观察；无法从未标注松手时刻的5秒试验推断持续无人扶持稳定，尚非长期自由平衡验收。仅分析，没有改参数或重启输出。

## 2026-11-02 历史：地面首测被启动前8°门槛中止，按用户要求放宽诊断窗口

用户报告瞬间保护并要求减轻。核对本轮日志：RUN=0、推理0、双轮速度0；进入WAIT_STABLE约1.077秒后，腿PD已有效、四关节误差约±0.015rad时pitch−8.013°触发 `ground_trial_tilt_limit`。这是3°启动/8°停止窗口过窄导致轮策略从未启动，不是本次轮速过激或超速。STOP11.894ms确认关腿轮，通信解析错误0，服务MainPID0/failed/Restart=no。原始归档与摘要 `outputs/robot-link/ground-trial-20261102-01.zip`、同名`-summary.json`。

按用户放宽要求，已发布 `ground-trial-20261102-window20`：启动倾角恢复原正式10°，停止倾角恢复20°；同时明确放宽独立轮速退出6→20rad/s（约191rpm/模型轮周0.772m/s），避免过低速度边界继续中断纠偏。轮速变化不是本次RUN0故障的原因；新边界不是稳定性或物理限速保证。保留0.8N·m/5秒/100Hz/TTL30ms、原双下/失联/故障停驱，不改下位机、PD、权重或方向。用户此前已确认防倒支撑、双轮接地，本轮无需再次确认。

定向检查通过，包括本次−8.013°/腿误差0.014/零轮速可生成首RUN，12°等待仍保留OFF资格且回8°稳定后能启动，20°以上批内恢复仍锁存STOP。新包 `outputs/upper-ground-trial-20261102-window20.zip` SHA256 `183e5e36b22180ab9947eece1dd44807d471ecf113ef49b4b0058dca32b3c369`，Pi同名目录27文件及模型加载/暖机通过，ground-current已切换。仅ground_trial阈值/定向检查/发布配置/说明与上一版不同。服务已启动PID1958、active/running、Restart=no；启动快照WAIT_OFF、遥控离线、reference15/zero1有效、MCU OFF、腿轮关闭、轮速0、RUN0。用户需打开遥控先双下，再左下右中进行原有支撑地面短测；新实测尚未发生。部署证据 `outputs/robot-link/ground-trial-window20-deployment-20261102.json`。

## 2026-11-02 历史：地面诊断版已启动待机，用户已确认防倒支撑

用户确认双轮接地、可靠防倒支撑就绪并保持遥控双下后，已再次核对27文件及0.8 N·m/6 rad/s/8°/5秒配置，切换ground-current到 `/home/robot/wheelleg/upper-ground-trial-20261102-speedguard`，启动单次临时服务。PID1878、active/running、Restart=no；启动快照WAIT_RL，遥控在线，reference_mask15/zero_epoch1有效，MCU OFF、腿轮输出关闭、无fault、RUN0、轮速均0，roll约0.856°/pitch−1.711°。日志开启，等待用户新双下→左下右中；腿站稳后立即轮策略开始，不需人为倾斜，最多5秒或保护先到STOP，腿也退出PD。尚未执行本轮地面试验，禁止将待机状态当作落地验收。证据 `outputs/robot-link/ground-trial-startup-20261102.json`。

## 2026-11-02 历史：架空双轮响应确认，地面诊断版已部署但保持停止

用户报告slew15版轮动较快并超限，提出限速后直接下地。最新日志439条RUN，其中38条激活，激活0.380秒后右轮−6.0858/左轮+2.5303 rad/s、pitch4.940°，触发6 rad/s速度STOP；实际请求峰0.5388 N·m。18.951 ms确认腿轮输出关闭，最后轮速右−6.8711/左+3.3647 rad/s为停驱后惯性，不代表停止转动。CRC/header/partial错误均0，服务MainPID0/Restart=no。归档 `outputs/robot-link/airborne-slew15-test-20261102-01.zip` 与同名`-audit.json`。架空时轮地作用缺失，不能用持续倾斜下的加速判断落地平衡；无需继续重复该架空试验。

新增 `ground_trial` 单次地面诊断模式：新OFF→RL、腿站姿稳定和初始≤3°后即开始策略，取消WAIT_TILT和慢力矩斜坡，保留逐轮±0.8 N·m幅值；任一轮|速度|≥6 rad/s或roll/pitch≥8°即STOP，首次实际RUN尝试起5秒到期STOP，正常双下也结束且不自动重启。原始策略力矩/实际线包力矩分别记录，真实速度观测与历史力矩不变。未改下位机、协议、四关节PD、轮方向或权重。原ground/airborne检查及新增GROUND_TRIAL_OK通过，验证的是软件退出逻辑，不是地面平衡。

这不是闭环限速：模型半径0.03860195637 m下6 rad/s约57 rpm/0.232 m/s轮周速度，不能当作实测机体速度或保证不越过的上限。少量离线比较发现reset离地1mm的空载瞬态；补充两轮落地初始化后，原策略两例可回正，峰力矩0.794/0.714 N·m未触0.8，但轮速与机体速度明显脱耦，6 rad/s会提前中止。不能宣称本模式通过地面闭环仿真；没有依据部署未经验证的软限速或扩大首测力矩。报告 `ground-speed-guard-comparison-20261102.json` 与 `ground-speed-guard-settled-audit-20261102.json` 在 `outputs/robot-link`。用户已获知需有防倒支撑，STOP会同时撤掉腿PD，不能直接松手自由平衡。

新包 `outputs/upper-ground-trial-20261102-speedguard.zip`，SHA256 `f4dbc3dfd6bd4ecefc56950dc2d4a5bdee0ddf6da0312ba2a8d5652a8c3c8727`；Pi目录 `/home/robot/wheelleg/upper-ground-trial-20261102-speedguard`，27文件哈希和不打开UART的模型加载暖机通过。**未启动新程序，未切换ground-current（仍指向slew15），MainPID0/failed为上一轮保护退出，Restart=no。** 最终部署证据 `outputs/robot-link/ground-trial-deployment-20261102.json`。先前短暂准备过2.8上限的未运行包，已被0.8版替换，初始准备证据单独保留，不是当前发布。等待用户回答是否已准备可靠防倒支撑、双轮接地和遥控双下；回答前不启动电机输出。说明 `robot_link/GROUND_TRIAL_20261102.md`。

## 2026-11-02 历史：确认慢斜坡在8°保护前请求不足，调整架空力矩变化率

用户反馈waittilt版仍无明显转动。本次365条RUN中296条零轮力矩等待、69条激活，检测到倾斜后约0.69秒达到8°保护；raw峰值右0.8333/左0.7311 N·m，而0.5 N·m/s斜坡下两轮实际请求峰均仅0.3260 N·m，尚低于此前实测起转请求量级。轮使能和IMU变化已有记录，解析错误0；STOP约18.169 ms确认腿轮关闭，服务退出且Restart=no。最新归档与审计在 `outputs/robot-link/airborne-waittilt-test-20261102-01.zip`、同名`-audit.json`。

新发布 `airborne-20261102-slew15` 仅将架空请求力矩变化率调至1.5 N·m/s，10ms通常最多变化0.015 N·m、20ms封顶最多0.03 N·m；保留0.8 N·m幅值、6 rad/s轮速STOP、8°倾角STOP、3°启动门控、WAIT_TILT30秒/激活5秒、100Hz及30ms源期限。未改下位机、协议、四关节PD、轮方向或策略权重。AIRBORNE_OK和GROUND_OK定向离线检查通过。对同一记录raw请求作纯限幅器对照，约0.459/0.541秒达到0.6 N·m，峰值右0.8/左0.731 N·m；这不是重新推理或新物理轨迹预测。

Pi发布目录 `/home/robot/wheelleg/upper-airborne-20261102-slew15`，25文件哈希及不打开UART的模型加载暖机通过，ground-current已切换。包SHA256 `80b75ae303fae510e0e5143a4cebaf3c719a96f49ac792ecf90cfa010ece89d1`。仅airborne实现/对应检查/发布配置/说明与上一发布不同，其余代码及模型哈希一致。服务PID1720、active/running、Restart=no；启动快照WAIT_RL、遥控在线、参考15/zero1有效、MCU OFF、腿轮关闭、RUN0、轮速均0。日志开启，等待用户架空切档短测；不代表落地平衡验收。证据 `outputs/robot-link/slew15-deployment-20261102.json`。

## 2026-11-02 历史：IMU保持倾斜核对通过，改为倾斜触发的受限架空测试

用户反馈受限版轮不转并称已明显倾斜。首测实际501条RUN/4.998446秒，raw峰右0.177924/左0.161174Nm，0.8Nm cap从未触发，wire与斜坡实现一致；499条来源帧已报告轮使能，MCU有非零历史，无故障，5秒到期STOP后16.46ms确认关输出。整段259s日志pitch仅1.284～1.565°。追加60s只读动作采样仍1.386～1.461°；为排除动作与采集窗口错开，用户先保持整个机体连MC02前倾约10°再回复，然后读取5秒，486帧pitch12.158～12.287°，证明姿态能随实物倾斜变化。未修改下位机；源码核对真实BMI088链路，没有固定姿态分支。先前倾斜未出现在有效输出记录中，未据此加大力矩或改变反馈符号。

用户已获知可以回正双下。测试流程修为 `airborne-20261102-waittilt`：腿稳定后以零轮力矩RUN进入WAIT_TILT，首个RUN尝试的pitch作为固定基线；相对俯仰变化≥1°且触发候选实际发送后，才开始5秒策略输出；无动作最多等待30秒后STOP。保持0.8Nm、0.5Nm/s、6rad/s超速、8°倾角停止、3°启动门控及100Hz。丢弃候选不激活，原始策略/零等待/受限请求和基线/激活时间均记录，故障优先。等待/激活/截止/限幅/STOP定向检查及原ground回归通过。

新Pi目录 `/home/robot/wheelleg/upper-airborne-20261102-waittilt`，25文件及模型校验通过，ground-current已切换。包SHA256 `940b9bc6e74c7682476b00f1aec49ad5953ed64214b43609150f0ca34305b18a`。已按持续授权启动wheelleg-ground服务PID1631、active、Restart=no；最新WAIT_OFF、遥控离线，标零仍有效zero_epoch1/reference15，机体已回到pitch约1.31°，RUN/TEST/STOP均0、无fault。待用户打开遥控双下→左下右中，腿稳后缓慢倾约4～5°触发测试。此版仍只做架空诊断，未落地验收。

证据位于 `outputs/robot-link/airborne-responsefix-test-20261102-01.zip`、对应audit.json、`imu-manual-20261102-01.zip`、`imu-held-forward-20261102-01.zip`、`airborne-no-motion-20261102-01-diagnosis.json`、`waittilt-deployment-20261102.json`。以下为历史记录。

## 2026-11-02 历史：受限架空版已部署启动，等待遥控上线并切档测试

用户要求“直接调整好，叫我测试”。新增独立 `control_mode=airborne`：沿用v3策略和100Hz，逐轮力矩最高0.8Nm、斜坡0.5Nm/s（首帧最多0.005Nm）；任一轮达到6rad/s或roll/pitch达到8°立即STOP；从首个RUN尝试起最多5秒，正常双下也结束程序，不自动重复。启动需原站姿/速度条件且倾角≤3°。STOP直接归零，不受平滑限制。成功发送float32值才推进斜坡；未发送候选不推进，步长最多20ms；保护在同批反馈中锁存、发送前复查，时间到期不能掩盖超速故障。日志加入策略原请求和实际受限线包请求。原ground模式独立保留，未改下位机、协议或模型权重。

针对性 `check_airborne` 与原 `check_ground` 全通过；发布25文件哈希、Pi模型校验/暖机通过。新目录 `/home/robot/wheelleg/upper-airborne-20261102-responsefix`，`ground-current`已切换；包 `outputs/upper-airborne-20261102-responsefix.zip` SHA256 `fbedf25ad2621ef87c445d06815d3909522e3c45f656b19188f31c01a7943329`。一次5秒只读检查收到454个FULL、46个STATUS、501合法帧，解析错误0且RUN/TEST/STOP均0。系统服务 `wheelleg-ground` PID1477、active/running、Restart=no；启动日志确认airborne限制，当前WAIT_OFF、无故障，轮输出和RUN计数0。参考有效zero_epoch=1/reference_mask=15，遥控离线，用户打开遥控保持双下即可观察新OFF，无需重复标零（如果未重上电）。

已准备通知用户：保持机体独立承托、双轮悬空，打开遥控双下后再左下右中；腿稳后轻微倾斜约2～3°，最多5秒或先达到保护条件自动STOP，腿也将退出PD，随后回双下并反馈。此版用于诊断空载响应，未验证正式落地平衡。说明 `robot_link/AIRBORNE_TEST_20261102.md`，部署证据 `outputs/robot-link/airborne-responsefix-deployment-20261102.json`。

## 2026-11-02 历史：修正版架空复测出现快速空转，已停机并完成日志检查

用户架空复测后回双下，询问响应是否过快。已停止系统服务，MainPID=0、inactive/dead、Restart=no；日志确认MCU OFF、腿轮关闭、最终轮速0。3380条RUN持续33.790336秒、99.999Hz，间隔中位10.001/P99 10.998/max12.991ms，计算中位0.374ms，无解析错误。新V3模型逐条精确重放误差0，gyro适配已实际生效。右/左峰值47.58/47.32rad/s（约454/452输出轴rpm）；第一次明显倾斜到约6°时，右轮约0.65秒由近零升至47rad/s，力矩约0.7～0.9Nm；全程最大力矩1.056/1.119Nm、未饱和，没有指令突发追帧。

数据支持架空条件下起转后加速过快，当前100rad/s保护过宽且没有低速封顶。机体固定改变了训练轮地运动，不能由此次空转直接判断落地稳定性，也不能直接归咎100Hz或再次翻反馈符号。建议后续先用短时、较低超速STOP门槛的架空模式，再做扶持落地复核。本轮未修改增益/限幅、协议或下位机，未再次使能。详情 `outputs/robot-link/GYROFIX_AIRTEST_ANALYSIS_20261102.md`；原始日志和曲线同目录，`gyrofix-airtest-20261102-01`前缀。

## 2026-11-02 历史：修正版已启动，等待架空复测切档

用户确认已准备好架空复测。启动前一次5秒只读检查通过：487个FULL、CRC/帧头/partial错误0，遥控在线、MCU双下OFF，zero_epoch=1/reference_mask=15、四关节与两轮模型参考均有效、两轮静止。按授权启动修正版 `ground-20261102-gyrofix` 临时系统服务 `wheelleg-ground`，PID1301、active/running、Restart=no，未安装开机自启。启动日志确认v3契约，当前WAIT_RL，RUN/TEST/STOP与在线推理均0，腿轮输出关闭、无故障。

已提示用户保持机体固定架空、两轮悬空，接近水平拨物理左下右中；腿站稳后策略自动启用，轻微前后倾斜观察3～5秒后双下，异常立即双下。截至本次记录尚未观察到切档或收到现场结果，不能记作轮输出成功或平衡通过。逐帧速度、姿态、角速度和力矩记录在 `/home/robot/wheelleg/upper-ground-20261102-gyrofix/logs/ground.jsonl`。以下为先前部署记录。

## 2026-11-02 历史：三轴gyro坐标契约修复已部署，保持停止

按用户“修正”要求，仿真 `state_from_mujoco` 改为世界角速度显式转到 base_link；当前 v3 spec 用完整 `R_BI.T` 在缩放/裁剪前适配旧策略所需惯性坐标，未重训或改变网络节点/权重。原始实机gyro和FULL日志继续是机体系，未修改下位机、电机方向、两轮力矩范围或v2/profile5/460800/100 Hz/30 ms协议。ONNX绑定gyro转换摘要，正式RUN拒绝旧v2或不匹配配置。新训练/导出默认使用v3，旧spec离线环境显式保留历史惯性gyro以便重现旧结果。

定向验证：12项接口检查、RUN/正式控制离线检查通过；196组多姿态三轴输入（72组涉及裁剪）与历史观测/动作最大差值0，四组±3°/±0.5 rad/s各3秒闭环通过。7061条历史命令精确复现，修正前后在倾倒末段的同状态单步力矩方向明显不同；历史回放不能当作修正后的实机轨迹。证据：`outputs/wheelleg-ppo/20261102-body-gyro-v3/validation.json`、`hardware-replay.json`。

树莓派新发布 `/home/robot/wheelleg/upper-ground-20261102-gyrofix`，`ground-current`已原子切换；23文件哈希及Pi模型加载/暖机通过，旧目录和日志保留。包 `outputs/upper-ground-20261102-gyrofix.zip` SHA256 `0bd81b0b101d94f5cd1cf94577c7459e54035eee9bc57371084f60bbcd665020`。一次5秒只读检查收到493个FULL、50个STATUS、544个合法帧，CRC/帧头/partial错误0，RUN/TEST/STOP与在线推理均0；link_ok=true。最终MCU OFF、腿轮输出关闭，遥控离线、zero_epoch=0/reference_mask=0。系统服务MainPID=0、Restart=no，仍保留上次倾角退出的failed状态，没有启动修正版RUN。下一次实测前需连接遥控并重新标零，修正后的实物平衡尚未验收。

发布说明：`robot_link/GROUND_RELEASE_20261102.md`；本次只读日志：`outputs/robot-link/gyrofix-check-20261102.jsonl`。以下均为历史记录。

## 2026-11-02 历史：自平衡增幅振荡后停驱，确认训练与实机gyro坐标不一致

用户报告修复机械后的最后落地自平衡“扶稳几秒后松手，约两次前后摆动”后倒下。完整100 Hz日志第3周期7061条RUN、70.602708秒；末段pitch −4.53°→+2.35°→−8.56°→+22.23°，约0.5秒摆动间隔、幅值增大，倾角STOP后18.947 ms确认腿轮关闭。服务PID0/failed，不会自动重启。最终失败轮速为右+22.876/左−19.037 rad/s，力矩未到±2.8饱和，推理约0.217 ms、末段命令最大间隔10.975 ms，解析错误0。

关键新发现已由主线程和独立代理双重离线复核：历史训练确实使用 `mj_objectVelocity(mjOBJ_BODY, base, velocity, 1)`，得到的是该base的惯性主轴局部角速度，却标作gyro_body。机体实际pitch_rate +0.5 rad/s时，训练gyro为[+.02140569,−.49954064,+.00097014]；实机输入则为真实机体[0,+.5,0]。固定ONNX在该同一物理运动下，直接输入机体gyro产生共同前向力矩−.2263 N·m，按训练坐标转换则+.2496 N·m，存在明确负阻尼方向错配。必须用完整R_BI.T而不是只翻Y；轮镜像方向无新增翻转依据。此前接口检查遗漏了惯性坐标与机体坐标的区别。

本轮只分析，未修改控制代码或重启输出。优先完成gyro坐标契约修复及离线核对，再恢复落地闭环；不能只修仿真观测后沿用未经适配的旧权重。详情和修复次序见 `outputs/robot-link/BALANCE_ANALYSIS_20261102.md`，原始日志、审计JSON、独立复现JSON与末段曲线均在同目录。

## 2026-11-02 当前：机械修复后轮输出已恢复，约100 Hz完整反馈日志已启用

用户确认机械修好并要求开启轮输出、记录速度与目标等。新增逐FULL反馈日志（约100 Hz，原5 Hz快照继续保留），包含主机收帧处理时间、MCU时间、session/sequence、完整速度/姿态/关节/历史力矩及接收处理结果；原逐RUN命令保留目标力矩、源反馈身份和推理耗时。start.signal_contract明确轮顺序右/左、速度rad/s及rpm换算，力矩策略无目标轮速（null），关节最终目标0但MCU实时斜坡目标不可见（null）。保留批内失效帧，丢弃CRC错误批不用于控制；日志失败仍能STOP并确认OFF，定向check_ground通过。未改模型、协议或下位机。

新发布 `/home/robot/wheelleg/upper-ground-20261102-telemetry`，ground-current已指向此目录；23文件哈希及Pi模型校验/暖机通过。包 `outputs/upper-ground-20261102-telemetry.zip` SHA256 `8b807faa820daf978cb784357326229a1307a705bf8bc52ddfad7bb86e2ce662`。日志 `logs/ground.jsonl` 单文件100 MiB、4个备份，总约500 MiB；旧发布及日志保留。系统服务PID954、Restart=no。

用户切左下右中并腿站稳后，确认RUN已发1824帧、约99.9965 Hz，腿轮输出有效、无故障，推理约0.215 ms。采样右/左轮速−1.009/−7.580 rad/s，两轮反馈均有非零值；请求力矩约−0.324/+0.376 Nm。最近196条命令全部可准确匹配已记录源FULL，日志加入后约100 Hz控制保持。当前按用户授权持续运行，双下退出；使能及日志验证不等于落地平衡或机械性能验收。

## 2026-11-02 当前：左轮机械阻尼异常，用户再次维修，所有上位机进程已停止

用户报告rearmfix运行时“左轮未移动、右轮高速”，随后双下并确认右轮停止驱动。检查时正式服务已退出，日志记录8971条RUN、约89.7秒，operator_off STOP成功；新5秒只读check也确认MCU OFF、腿轮输出关闭。原始运行日志及量化分析在 `outputs/robot-link/ground-rearmfix-run-20261102-01.zip`、`ground-rearmfix-run-20261102-01-analysis.json`。本次左轮449个活动快照中441个零速，8个非零；左右都有正负请求，不能简单归因为左负方向截断或力矩过小。软件负电流打包、CAN槽位及接收映射审计未发现明确问题，未修改代码或翻转符号。

在用户双下、仅手转左轮正反向时做了一次只读FULL采集（PID1239，后已SIGINT正常收尾，无RUN/TEST/STOP）。左轮反馈能出现正负值，约−3.321～+2.361 rad/s；早期手转段右轮为0，不能据此直接认定反馈反向。用户明确发现左轮“某段突然阻尼变小”且“正反转阻尼明显不同”，要求停止并进行机械维修。已确认无robot_link进程、串口空闲、服务MainPID0/inactive，采集末帧flags19（腿轮输出位关闭）。当前不自动重启或继续试轮。只读原始日志和摘要已归档在Pi新发布目录下 `manual-left-feedback-20261102-01.zip`，尚未下载本地；后续维修完成再读取。停止前提醒维修时断开电机电源。

## 2026-11-02 当前：上位机切档修复已部署，轮策略已确认开启

再次出现腿PD有效、轮RUN为0、WAIT_OFF且gates为空后，用户扶稳回双下，已正常停上位机并确认腿轮输出关闭。修复首条RUN前同一已授权RL代次内，信息性STATUS合并旧RL_ENTER误清FULL并撤销启动资格的问题；保留原FULL时间与源帧，不延长TTL，不放宽故障/零点/遥控/输出关闭保护。定向回归 `python -m robot_link.check_ground` 通过。仅运行循环、离线回归、发布配置/说明有变化，模型及协议哈希与原包一致，未修改下位机。

新发布 `/home/robot/wheelleg/upper-ground-20261102-rearmfix`，23文件哈希及Pi实际模型校验/暖机通过，固定入口 ground-current 已切换；旧目录保留。发布包 `outputs/upper-ground-20261102-rearmfix.zip` SHA256 `cdd0e5c673c0ca183d5d2b2227a30b1beab022dede85ed9b77b0c3ac3f13aef0`。系统服务PID1047，Restart=no。用户再次切左下右中后成功 RUN：session3571912010、epoch7/zero1，已发1385条RUN，约99.9926 Hz，最新推理0.215 ms、腿轮输出位均有效、无故障。最新快照俯仰+0.72°、两轮速度均0、请求力矩约右−0.0896/左+0.0709 Nm。当前维持用户授权的持续运行，未自动STOP；仍不能把输出使能验证当作落地平衡或实际轮转动验收。

## 2026-11-02 当前：维修及上下位机全重启后，上位机已重新启动

随后用户完成标零并要求开启轮输出。已核对四关节 reference_mask=15、zero_epoch=1，遥控在线、MCU OFF epoch4，上位机 WAIT_RL、无故障、RUN仍0。已提示用户拨物理左下右中并等待腿站稳；截至本次检查尚未观察到切档或实际轮使能，服务仍正常待命。

用户确认机械维修和上下位机全重启完成后，按要求恢复系统级临时服务 `wheelleg-ground.service`（PID903，active/running，Restart=no），串口 `/dev/ttyUSB0` 已恢复且通信正常。新session=3571911895，遥控在线，MCU OFF、mode_epoch=0/zero_epoch=0、reference_mask=0；本次重启后尚未标零。上位机处于 WAIT_OFF，RUN/TEST/STOP和在线推理均0，腿轮输出关闭、无故障。需要按原流程重新竖直标零并回双下；本轮只恢复程序，未执行轮输出实测，未改控制代码或协议。

## 2026-11-02 当前：用户机械维修，正式上位机已停止

用户反馈首轮实测先短暂平衡，随后后倾、轮速突增向后冲，外接线材断开；计划架空核对方向。只读日志分析显示加速集中于最后约0.4秒，左轮全部32个活动快照速度均为0，STOP确认时右轮45.813 rad/s、左轮0。静态模型/上下位机符号链一致，尚不能认定反馈反向；需恢复后现场分别核对两轮真实转动与反馈。记录内倾角STOP约12 ms得到OFF/输出关闭确认，没有串口解析错误，不能把已记录过程归因于断线后无保护。分析摘要：`outputs/robot-link/ground-run-20261102-01-analysis.json`。

USB-TTL断开曾导致/dev/ttyUSB0消失；用户接回并确认双下、机体架空后，按请求重启正式服务，PID2220，WAIT_RL、标零有效。用户随后表示正在机械维修、修好再继续，因此已停止系统服务：MainPID=0、inactive/dead、正常stop_requested退出。本次重启期间RUN/TEST/STOP和在线推理均0；退出前MCU OFF、epoch8/zero1、腿轮输出位均关闭。没有待运行的自动测试或自动重启，没有修改控制代码、下位机或协议。等待用户维修完成后再恢复。

## 2026-11-02 当前：正式轮输出已运行，倾角保护停驱

用户完成烧录、标零并要求开启轮输出。首次切档后上位机仍 WAIT_OFF、轮输出为零；用户保持扶正重新双下→左下右中后，epoch7 成功进入 RUN，腿轮输出位均已开启。实际写出 642 条 RUN，首末跨度 6.409941 秒，100.000825 Hz；推理耗时中位 0.2164 ms、P95 0.2279 ms、最大 0.5461 ms，串口解析错误为零。随后触发 `ground_tilt_limit`（roll/pitch 超过20°），发送 STOP 并观察到 epoch8 OFF、腿轮输出关闭；STOP 确认时俯仰约23.96°。服务以故障状态退出，没有自动重启。已要求用户回双下并提供机体和两轮现场表现，尚待回复，不能据此认定完成落地平衡。原始日志及摘要归档于 `outputs/robot-link/ground-run-20261102-01.zip`，单独摘要为 `ground-run-20261102-01-summary.json`。

启动资格待调查：纯内存审计可复现“RL_ENTER 未 ACK 时，腿启用的新 event_id 仍合并该事件，导致同 epoch STATUS 清缓存并撤销 off_token”的路径；现场未逐帧记录该事件，不能确认它就是首次未启轮的原因。本轮未修改或部署任何控制代码，未更改下位机或协议。以下为此前启动与部署记录。

## 2026-11-02 当前：正式上位机已按用户要求启动，等待下位机烧录与标零

正式入口已作为本次系统级临时服务 `wheelleg-ground.service` 启动，以 `robot` 用户运行；不依赖 SSH 连接，没有开机自启，`Restart=no`。启动确认 PID 2049、active/running，状态 WAIT_OFF，RUN/TEST/STOP 与在线推理计数均为 0。最新反馈为 OFF、遥控离线、zero_epoch=0/reference_mask=0、腿轮输出关闭、无故障。正式入口已经启动，但尚未进入轮策略输出或完成落地平衡验收。烧录时保持双下；首次 RUN 前下位机正常重启/重新标零会清除启动资格并继续等待，USB 串口 I/O 异常则退出。停止后台进程可在树莓派执行 `sudo systemctl stop wheelleg-ground`。以下“正式 RUN 尚未启动”属于此前部署检查记录。

## 2026-11-02 当前：正式常驻上位机已部署，仅check-only通过

固定正式入口为`/home/robot/wheelleg/ground-current/run_ground.sh`，指向`/home/robot/wheelleg/upper-ground-20261102`。23个发布文件哈希、真实ONNX校验/暖机及Pi离线`check_ground`均通过；发布包SHA256为`26014e92de5d13bc597c4d4219ab70ff3d31e5db12a30fac6ad6c3ba0f7b7529`。启动命令、状态机与部署说明见[正式上位机发布说明](robot_link/GROUND_RELEASE_20261102.md)。

唯一一次5秒check-only收到496个FULL、50个STATUS、547个合法帧，CRC/帧头/partial错误均0；链路检查期间RUN/TEST/STOP/策略推理计数均0，`fault=false`、`exit_reason=check_complete`。结束时MCU为OFF、`mode_epoch=20/zero_epoch=1`，参考及hip_model掩码15、wheel_model掩码3，无fault，遥控离线、腿轮输出0。**新的正式RUN入口从未启动，尚未完成自由下地或平衡验收；没有自动试跑。** 此前架空两轮响应、正向逆时针与STOP结果保留为历史验收。

正式版保留四关节PD＋两轮原策略RL、profile5/460800/100 Hz反馈驱动、30 ms源期限和±2.8 N·m；正常OFF→新RL可多次运行，故障停发并STOP后退出，需手动重启。已去除探测专用时限/幅值/速度限制，保留训练范围20°/100 rad/s保护与启动稳定门控，未增加未经标定的摩擦补偿。

此次正式上位机发布未改写下位机目录。用户授权的并行下位机对话已整理正式默认配置，其ground.hex与canfix的SHA256相同；核对的13个通信文件及上位机`protocol.py/protocol_v2.py`保持不变。下位机头文件默认配置、文档和测试等由该并行对话更新。以下为正式常驻版本部署前的测试/入口历史；当前操作以顶部发布说明为准。

## 2026-11-02 历史：正式常驻版本部署前，两轮架空初步链路核对完成

右/左单轮探测分别110/88条RUN、约100.183/100.158 Hz；最大请求0.435180/0.347428 N·m时达到速度条件，活动峰值2.530305/2.121311 rad/s。两次均触发速度停止并正常STOP，新状态OFF、reason7、腿轮输出位0、CAN力矩历史0。用户确认左右均明显转动，正电流从输出轴看向电机均逆时针，正常停驱。**架空初步轮链路核对完成，尚未自由下地或进行平衡验收。** 这些N·m是命令/模型换算值，不能当成精确静摩擦或测得的力矩。

两轮手转均能完整一圈，右轮起转较费力，转起后感觉相近；未发现右轮装配干扰或卡线。最新探测目录`/home/robot/wheelleg/upper-probe-right-20261102`支持单轮选取、peak≤0.8，默认both/0.4；原策略RUN仍在`/home/robot/wheelleg/upper-run-20261102`。**最终保持OFF，串口已释放，没有下一次自动试跑；未改模型、重训或加入摩擦补偿。** 详情与原始统计见[轮探测报告](robot_link/WHEEL_PROBE_20261102.md)。以下为此前低力矩/双轮探测等历史记录，不代表当前未通过。

## 2026-11-02 探测前记录：03小电流反馈已建立，尚未起转

canfix已由用户下载、重上电并重新标零，103920字节Flash与AXF匹配，本次启动`zero_epoch=1`。第三次低力矩RUN（03-current）写出272条请求，首末跨度2.708858秒、100.042 Hz；正常计时结束并主动STOP，随后新STATUS/FULL为OFF、`last_reason=7`、腿轮输出位0，CRC/帧头/解析错误0。`--seconds 3`含握手，并非完整3秒输出。

配套只读CMSIS-DAP采样共109点，其中21点`owned=1/state=2`；右/左提交电流码中位为[-471,416]，C620反馈原始电流码中位为[-481,423]，这些活动样本的原始转子rpm均0、反馈年龄0～1 ms。全程采样`tx_errors/expiry_zero_count/can_fault_stage=0`。首末`cycles/confirmed_batches`从1125/1125到1669/1668；正常STOP可能取消最后在途批次，**差1不能单独判为CAN失败**。采样非原子，间隔中位128.5 ms、最大366.1 ms，只用于多点趋势；反馈码不直接换算N·m，不据此推断逐帧峰值或精确电流跟踪。

结果支持小电流已经建立但仍未带动起转，与起转力矩不足或机械阻力一致；结合用户双下时起转需用点力，静摩擦是可能因素，尚未精确测量其阈值，也未完全排除其他故障。**该阶段机械响应与方向尚未通过。** 该阶段随后准备了有上限wheel-probe：0→0.4 N·m用1秒，保持0.3秒，轮速到2 rad/s停止；其后先执行一次双轮探测，再分别执行右/左单轮探测；最终结果见顶部报告。腿1.0 rad/s、Kp50/Kd0.8/±3.5 N·m、四PD＋两轮RL及30 ms源期限保持。

此前01/02各282条RUN、首末2.807891/2.808604秒、100.075/100.050 Hz，均正常STOP；01调试563批提交/563批确认、错误0。01用户漏看后明确要求02重试，02用户报告两轮无明显转动，每次仅5个活动FULL样本且轮速均0。它们说明短时传输/STOP通过，不能代替机械动作验收。

本次：[03 RUN](outputs/robot-link/first-wheel-run-canfix-20261102-03-current.jsonl)、[只读电流采样](outputs/robot-link/canfix-current-trace-20261102-01.jsonl)、[累计统计](outputs/robot-link/canfix-wheel-run-summary.json)。此前：[01 RUN](outputs/robot-link/first-wheel-run-canfix-20261102-01.jsonl)、[02 RUN](outputs/robot-link/first-wheel-run-canfix-20261102-02.jsonl)、[01实板读取](outputs/robot-link/first-wheel-run-canfix-20261102-01-debug.json)。详细过程见[CAN记录](robot_link/FIRST_WHEEL_RUN_CAN_20261102.md)。

以下为canfix复测之前的历史记录；其中未烧录、未RUN或STOP未验收均指当时状态，当前以上述结果为准。

## 2026-11-02 首次轮RUN记录（修正前）：CAN_ERROR提前退出，尚未完成轮验收

换为机载电池、遥控充电并重上电后，用户重新竖直ZERO，本轮 `zero_epoch=1`；与此前rate10长日志的 `zero_epoch=2` 属于不同上电周期。用户确认机体固定、双轮悬空自由转动，腿PD进入站姿后执行计划3秒的首次正式RUN。上位机实际只写出2条RUN，右/左轮请求分别为 `[-0.120018,+0.095460]`、`[-0.126517,+0.095009] N·m`，随后下位机 `mode_epoch=3→4`、OFF、`last_reason=5 (CAN_ERROR)`；上位机因状态/代次失效锁存停发并发送STOP。

STOP报文写出成功，之后新STATUS/FULL确认OFF、腿轮输出位0，最终历史轮命令和轮速均0。此处是**故障已退出后的STOP与关闭状态观察**，不算“主动STOP结束正常轮RUN”的实物验收。全程未观察到轮输出使能位；用户修正现场观察为“两轮没有动作，右后大腿动一下”，该腿动作可能是失能自然回落，不能算作轮响应。

串口CRC/帧头/解析错误均0；`rejected=250` 是握手前旧会话帧被上位机过滤，不是下位机拒绝250条RUN。`run_send_rate_hz≈146.4` 仅由2帧间隔计算，无稳定频率意义。**该首故障阶段3秒轮运行性能、轮方向和正常RUN下的UART STOP均未通过验收。** 首次记录时尚未修代码、未再次运行，CAN故障路径待查；后续调试与修正见本页顶部，不能把CAN_ERROR原因码本身当成根因证据。日志：[first-wheel-run-20261102-01.jsonl](outputs/robot-link/first-wheel-run-20261102-01.jsonl)。用户当时已确认遥控双下。

以下rate10与其他条目是本次换电重启前的历史进展；当前现场状态以本节和[现场记录](robot_link/GROUND_TEST_PROGRESS_20261102.md)为准。

## 2026-11-02 历史：rate10架空PD复测完成，当时轮RUN与UART STOP待核对

用户已通过Keil烧录 `RM_Ground_Template_ground_test_rate10.hex` 并重上电，本次ZERO完成后 `zero_epoch=2`。100 Hz逐帧日志记录13段架空腿PD（mode_epoch 5～29奇数段），用户反馈更顺畅、无明显过冲、双下正常退出。活动段完整反馈与参考/关节掩码有效、遥控始终在线，无故障；17960个FULL全部接受、CRC0，实际100.001 Hz。首段共同运动速度约0.993～0.996 rad/s，最长关节在1.41秒进入±0.02 rad；未采样到q过零，最大收敛回摆0.001947 rad（约0.112°）。详情见[rate10分析](outputs/robot-link/ground-rate10-summary.json)；这些角度来自电机轴编码器按减速比换算。

当前保留原线性入站姿 `MC02_HIP_TARGET_RATE_RAD_S=1.0` rad/s、Kp50/Kd0.8/输出端±3.5 Nm。已烧录rate10产物SHA256为 `48C0E6B81CD32DFC10DD6B215DEC5767AB97ADB7F97AF0F10BFC7F3F16FD09F1`，Keil 0错误/0警告，实际adapter定向检查通过；rate06产物保留。

本参数只定义进入站姿时的目标过渡速度，不是电机速度上限或RL更新速率。当前四关节PD＋两轮RL结构保持；未来若改为关节RL动作，需要另行定义动作接口并匹配训练。monitor已自然运行180秒结束并释放串口，最终输出关闭后1.82秒遥控才离线，期间保持epoch30/OFF。当时尚未执行轮RUN，UART STOP尚未实物验收；该阶段正在确认轮悬空及恢复遥控的现场条件。当前记录与下一步以[现场记录](robot_link/GROUND_TEST_PROGRESS_20261102.md)为准；以下条目均为历史进展。

## 2026-11-02 现场发现DT7左右映射反转，修正版待复测

控制固件首次现场检查通信正常、遥控在线、tracking=15，但尚无零点参考。用户物理左中右下触发的实际事件为RL_ENTER而非ZERO，用户确认操作侧；因此修正mc02_remote.cpp生产接入为left=s[1]/right=s[0]，原始位解码与RemoteCore语义不变。真实DBUS解码/ISR队列/接入9档及STOP/失联定向检查通过，Keil0错误0警告；生成ground_test_rcfix.hex（AC160F4B…AB90F5C），原ground_test.hex同步，旧控制HEX另行备份，comm_test.hex未变。已请用户烧录修正版后继续设零。当前还没有实体RUN或PD成功记录。详见[现场记录](robot_link/GROUND_TEST_PROGRESS_20261102.md)。

## 2026-11-02 下位机控制构建已切换，可烧录做扶持测试

已读取上位机最新对话并核对正式RUN实现与部署记录。Keil目标C/C++ Defines显式设置MC02_COMM_TEST_ONLY=0，现有腿PD、设零、profile5轮RUN执行路径恢复；头文件未覆盖时仍默认1以保留纯通信构建。未改动控制增益、方向、减速比、30 ms期限或底层外设。UART10为460800/profile5/100 Hz，PB1关闭，UART7仍115200。遥控RL独立启腿PD，轮还需有效RUN与腿目标过渡完成。

Keil编译0错误/0警告，Code100224、RO3400、RW760、ZI43616。专用文件为下位机/RM_Ground_Template/MDK-ARM/Build/default/RM_Ground_Template_ground_test.hex；旧comm_test.hex保留并校验原SHA256一致。上下位机RUN软件检查、真实C/Python profile5协议检查、腿PD/轮执行、遥控设零/退出与命令邮箱定向检查均通过。

本轮未烧录、未连接串口执行RUN。下一步按下位机/RM_Ground_Template/Docs/mcu-ground-test.md烧录控制版，遥控双下、竖直设零、确认reference与hip_model掩码15及FULL有效，再扶持核对腿PD、轮响应与双下/STOP退出后下地。上位机命令与交接位于robot_link/GROUND_TEST_RUNBOOK.md；以下为历史记录。

## 2026-11-02 上位机 RUN 已补齐并部署，待现场标定与动作核对

已读取下位机对话提出的剩余需求，完成profile5/460800/100 Hz反馈驱动的正式`upper_v2 --mode run`，保留30 ms源期限；只用匹配正式策略，完整反馈/参考有效且腿输出启用后发送。运行中CRC/会话/epoch/反馈失效锁存退出，正常或异常退出尝试STOP并最多250 ms观察新OFF/输出关闭；不把写入当作逐条接受或执行。默认monitor，无自启。

定向离线RUN门控及真实serve_full假通道生命周期检查通过，包括部分RUN写失败仍STOP、monitor/test退出不附加STOP。已部署到Pi `/home/robot/wheelleg/upper-run-20261102`，20文件哈希一致；仅做3秒monitor，252个FULL、CRC0、控制请求0。现场tracking_mask=15，reference_mask=0、hip_model_valid_mask=0，遥控离线；IMU/轮反馈有效、腿轮输出关闭。

此前真实profile6策略性能已通过：993/993请求接受、MCU接收100.09 Hz、常规观测构建+推理中位0.216 ms、首次5.678 ms、源年龄最大14 ms，无CRC/缺报/期限空窗。该性能测试未建立腿部有效参考，不能替代动作验收。

本轮未切换或烧录下位机，当前COMM_TEST_ONLY=1仍保留。上位机软件缺项已解决；仍需控制构建、遥控上线、竖直设零和扶持PD/轮方向/双下退出核对。当前交接与命令见 [GROUND_TEST_RUNBOOK.md](robot_link/GROUND_TEST_RUNBOOK.md)，部署实测见 [RUN_DEPLOYMENT_20261102.md](robot_link/RUN_DEPLOYMENT_20261102.md)。下文为历史进展。

## 2026-11-02 改为带正式回报的纯通信测试版本

用户明确这次只测通信，腿部不要输出。当前默认MC02_COMM_TEST_ONLY=1：腿PD/轮执行入口关闭，Remote不能授予输出权，任意遥控档或UART RUN均不能解锁；设零档映射OFF，不发FE、不改硬件零点，保留周期FD和轮零。原控制实现保留，测试以显式编译开关0作回归，当前Keil无该覆盖。

新增profile6 HELLO_ACK(2,1,6,100,2.8)，物理UART10仍460800，真实FULL_STATE100 Hz及有效位不变。现有32字节COMMAND在profile6交独立通信测试模块，不查RC/IMU/电机/设零，不伪造反馈；仅检查真实已发引用/epochs、字段、顺序和源TTL1～30ms。TEST只建立计时，RUN统一拒绝16，STOP只结束测试计时，不调用电机或实际Command邮箱。

新增正式COMMAND_REPORT0x21，72字节载荷：请求身份与Pi时间戳回显、MCU接收时间、源年龄/剩余期限、结果/原因/测试标志、累计接受/拒绝/到期/回报丢弃/CRC/头错误。8项静态队列，TX成功才出队，溢出明确计数；CRC坏帧不伪造逐条ACK。MCU时间字段为us但分辨率1ms；Pi RTT用Pi自身时钟，MCU排队/源年龄只在MCU钟内比较。

提供独立Scripts/comm_test_client.py（pyserial+stdlib），不改现有上位机production程序；自动profile6，每新反馈发零力矩TEST、匹配正式回报，输出jsonl与RTT/source-age/queue的p50/p95/max及拒绝/缺报统计。无需启动策略或让腿站起。当前旧upper_v2未知profile6，应使用新脚本或由上位机对话按Docs/comm-test-wire.md接入。

当前操作表已重写为下位机/RM_Ground_Template/Docs/mcu-pi-test.md，原先进入RL启动PD的步骤作废。主机检查与编译后提供专用RM_Ground_Template_comm_test.hex；未烧录或实物串口测试。本条覆盖下面控制版“RL启动腿PD”的当前行为描述。

## 2026-11-02 下位机实测准备完成

已读取上位机最新对话与时序交接，实施首选UART10 460800 8N1、profile5完整反馈目标100 Hz、原源状态起算1～30 ms期限；C与.ioc一致，UART7仍115200/PB1加热关闭。profile2/3保留语义，4/60 ms备选拒绝。现有Pi上位机默认仍旧配置，必须显式--baud 460800 --profile 5；本轮未改上位机production代码。

完成mc02_wheel_control：1ms底盘轮询、5ms双轮提交，仅profile5有效RUN+当前遥控/反馈/epoch+腿PD运行且目标斜坡完成可启用。复用既有±2.8Nm/电流系数、右CAN2第1槽/左CAN1第2槽；TEST永不执行。独立轮所有权防止Remote周期零干扰，失效立即取消旧pending并双零，CAN失败/长调度gap沿用OFF与双下解锁。普通轮超时不关闭独立腿PD，合法STOP退出全部RL。

命令引用严格递增，同一/较旧状态不能用新COMMAND序号或更大TTL续期；增加本地接收年龄、剩余期限、超时拒绝与名义覆盖gap统计，不扩大高频帧。修复PD重入target_reached旧值，以及旧CAN批次被新命令续期问题；批次保留自身deadline，已发完旧力矩到期时也不等5ms周期，立即替换新命令或归零。

验证：真实C协议与当前Python FullMonitor在模拟460800双向线时下，2.5秒250帧、TEST连续接受无稳态到期；实际轮执行/力矩CAN适配器假HAL、旧监视兼容、引用/STOP/失败/时钟回绕、PD重入和基线检查通过。软件模拟不等于实物100 Hz验证。完整固件已编译，未烧录、未实物驱动。固件在下位机/RM_Ground_Template/MDK-ARM/Build/default/RM_Ground_Template.hex。

实测操作表：下位机/RM_Ground_Template/Docs/mcu-pi-test.md。先烧录并做真实MCU→Pi的monitor/TEST_ONLY/STOP，保存jsonl和MCU统计。当前上位机无RUN入口，因此下位机执行代码虽已接通，实际轮闭环仍待上位机补入口及实板验收；不能强置Debug授权代替RUN链路。本条更新以下历史记录的“轮周期未接、115200、profile5待同步”。

## 2026-11-01 提高串口波特率的短测与选择

按用户建议实测230400和460800，每档2秒，均使用完整反馈、实际策略推理和TEST_ONLY。230400收发139/139、回环中位25.309 ms/最大27.538 ms、实际69.5 Hz；460800收发174/174、中位9.880 ms/最大20.286 ms、实际87 Hz，两端CRC错误均0。首选更新为460800、interface 5、目标100 Hz、保持源状态30 ms期限；上位机已实现该合同，下位机待同步UART10波特率、握手和10 ms调度。真实MCU100 Hz和执行时序尚未验证。115200/50 Hz的profile 4/60 ms方案降为备选。详细交接在robot_link/UPPER_LOWER_TIMING_HANDOFF.md。

## 2026-11-01 完整观测上位机与时效修正

已阅读下位机最新对话和代码，upper_v2默认interface 3/115200，支持FULL_STATE、真实策略影子推理、TEST_ONLY及显式STOP；修正本地腿PD输出位和STOP原因码兼容。保留profile 2旧角度监视。profile 4提出接收引用年龄<30 ms与源状态+60 ms到期分离，旧profile 3仍为30 ms；下位机C实现待同步。2秒双USB短测实际46 Hz，92个完整观测/92次推理回传/19次ACK、CRC错误0；PC端回环中位36.872 ms、最大65.703 ms，67/92超过30 ms，未通过时效验收。未开放RUN，100 Hz策略与50 Hz链路需匹配。交接在robot_link/UPPER_LOWER_TIMING_HANDOFF.md，下位机Docs/upper-timing-handoff.md提供入口。

## 2026-11-01 下位机完整反馈与COMMAND接收完成

用户另确认M3508两轮正电流逆时针时反馈rpm均正。已将下位机四关节和两轮model_sign全设+1，按新模型dm_cw_m3508_ccw_v2同步q_ref为[-1.401378575435,+0.923092709642,-0.923092709642,+1.401378575435]。本地关节PD不再因方向未填停在WAIT_CONFIG；有效设零/反馈并遥控入RL后可实际输出。

UART10仍115200 8N1，新增interface 3显式握手选择（ACK role2/mode1/interface3/50Hz/2.8Nm），上传FULL_STATE 0x14，156字节载荷/182字节整帧，包含完整模型观测、epoch、年龄和有效位。旧interface 2/100Hz角度监视保持兼容，上位机production本轮未改；新上位机必须明确升级握手和解码，不重复q_ref/减速比/IMU轴转换。

COMMAND 0x20已实现32字节接收：STOP0、TEST_ONLY1、RUN2；校验CRC/session/递增seq、已发完整状态引用、当前mode_epoch/zero_epoch、遥控与反馈、有限±2.8Nm和源快照起算1～30ms TTL。非法/过期/退出/串口错误/重连清邮箱。STOP跨重连保留，由底盘任务退出RL，恢复须双下重新解锁。RUN/TEST仅存邮箱，轮输出仍关闭，最后CAN力矩历史不因收到新命令改变。

剩余单片机项是两轮周期力矩执行及配套门控。当前50Hz完整帧加10Hz状态为9680B/s；完整反馈与COMMAND最短线时往返约20.84ms，与30ms TTL和20ms更新周期组合存在命令覆盖空窗，接连续轮RUN前需联合上位机解决链路/控制周期/TTL预算。本轮保留原时效边界，未宣称连续100Hz RL就绪。

验证：完整帧实际C布局/CRC、命令模块、旧Python监视兼容、新profile115200线时交互、源时刻+23ms接收/+30ms到期、STOP及真实Remote_Poll回归通过；配置/PD/反馈已有检查通过。Keil最终0错误/0警告，Code94412、RO3380、RW688、ZI42216；hex为下位机/RM_Ground_Template/MDK-ARM/Build/default/RM_Ground_Template.hex。未烧录、未实物输出。本条更新以下历史记录中sign待填、完整反馈/COMMAND未接入的状态。协议详见robot_link/PROTOCOL_V2_HANDOFF.md。

## 2026-11-01 电机正方向与策略同步

已同步树莓派`/home/robot/wheelleg/policy-20261101-motor-directions`，current-policy已指向该目录；14个策略包文件与10个上位机包文件哈希一致，Pi离线推理通过。upper-v2采用新q_ref及四个默认+1方向。此次没有进行电机控制。

按用户确认：输出轴看向电机，DM3519正力矩顺时针，M3508正电流逆时针。工作模型四个DM轴改为局部-Z、两轮保持+Z，镜像body旋转和gear=1保留。四个q_ref反号，模型至硬件的四关节角度/力矩sign及两轮力矩sign均为+1；原始轮速符号仍待独立确认。PPO/ONNX已作等价坐标转换，推荐目录outputs/wheelleg-ppo/20261101-motor-directions-v2，没有重新训练。32组数值对比和一次3秒配对仿真通过，各刚体轨迹最大差0；验证报告outputs/motor-directions-20261101/verification.json。详见MOTOR_DIRECTIONS.md。未改动下位机使能配置，未进行实物闭环。

## 2026-11-01 区分DM关节与M3508轮电机正方向

用户确认从输出轴看向电机：DM3519正T_ff为顺时针，M3508正C620电流为逆时针。轮力矩接口本来按正C620电流方向定义，因此运行时换算保持原符号、不额外反转；已补充接口注释、电机映射和通信/反馈文档。四关节和两轮模型sign仍未填写，轮速rpm反馈方向仍单独待核对。本次仅说明语义，未改控制数值、未烧录。

## 2026-11-01 站姿PD实际路径与完整反馈整理

新增本地四关节站姿PD：模型目标0、Kp50/Kd0.8、输出端限幅3.5Nm，目标从当前姿态以0.3rad/s过渡。Chassis目标1ms周期，四零MIT→FC→新state1反馈→周期纯力矩；退出/反馈失效/CAN失败停止并FD。复用遥控退出和双下解锁，只保留demo必要联动，不加姿态/温度/电源保护。腿输出与轮授权分开，轮保持零电流，未接UART10 COMMAND。

新增MC02_Feedback一致快照：body姿态/gyro/accel/投影重力，四关节位置和差分速度，两轮rpm按3591/187转输出轴rad/s，最近轮命令、年龄/有效掩码与诊断。CAN解码写入与读取加相同临界区。完整反馈仅内存接口，串口完整状态上传仍待完成。

用户最新确认：DM编码反馈为转子角度，展开后除19.20321得到输出轴rad；MIT T_ff为输出轴Nm，不再乘除减速比。正扭矩从输出轴看向电机为顺时针。配置集中在App/mc02_control_config.c，MC02_HipPositionScaleConfirmed=1、MC02_HipOutputNmToMit=1.0f；四关节/两轮模型方向仍未确定，sign保留0，PD继续WAIT_CONFIG，模型反馈字段尚未有效。未烧录、不驱动电机。

本次单位确认后重新编译通过：0错误/0警告，Code89916、RO3368、RW672、ZI40944。现有PD适配检查新增覆盖“单位已经确认、方向仍为0”的当前配置，确认不发FC或力矩。关节输出配置现在仅剩四个模型方向值待填写；两轮方向仍用于后续完整观测和轮RL接入。

定向PD/实际CAN适配/反馈三配置、遥控与轮门控、原电机接收主机回归通过。Keil编译0错误/0警告，Code89916、RO3368、RW672、ZI40944。说明：下位机/RM_Ground_Template/Docs/hip-stance-demo.md及feedback-state.md。

## 2026-11-01 IMU机体坐标与两轮力矩底层

已完成IMU固定安装转换：采样先转为(sensor_y,-sensor_x,sensor_z)，再在机体系做零偏与融合。公开四元数、角速度、加速度、bias及VOFA统一X前/Y左/Z上；保留真实初始倾角、启动yaw=0，不加旧日志小角度补偿。原始vofa+.csv保持传感器坐标历史记录。

两轮新增wheel_torque与mc02_wheel_torque模块，按用户提供系数0.00030029296875 Nm/电流码、逆3330.081300813008转换，含减速箱输出端，不再乘减速比。保持策略±2.8 Nm限幅，右CAN2/0x200第1槽、左CAN1/0x200第2槽；既有零电流路径已复用新接口。接口单位为各自电机正电流方向输出端Nm，模型方向sign仍需确认。当前output_enabled仍为0，没有接入RUN、COMMAND或关节PD；本次不烧录/驱动实机。详见下位机/RM_Ground_Template/Docs/wheel-torque.md。

验证：IMU实际任务六方向/复合倾斜初始化、轮力矩换算与真实适配层假HAL、遥控失能设零回归、VOFA均通过。Keil增量编译0错误/0警告，Code84340、RO3340、RW656、ZI39144；hex位于下位机/RM_Ground_Template/MDK-ARM/Build/default/RM_Ground_Template.hex。软件检查不等于实板输出验证。

## 2026-11-01 IMU VOFA采集与CAN2问题定位

用户确认CAN2无反馈由线材问题引起，未为此修改CAN代码。用户实测车体方向：rpy_rad[0]抬头正/低头负，[1]右倾正/左倾负，[2]左转正/右转负，均从车辆自身视角定义；安装变换待日志核对。下位机新增UART7 PE8 TX的VOFA+ JustFloat发送，115200 8N1、50Hz、24通道，包含原始轴顺序的欧拉角/四元数/角速度/加速度、有效位、零偏和时间。使用静态缓冲非阻塞发送，修正旧VOFA函数栈数组异步发送的生命周期问题。操作表见下位机/RM_Ground_Template/Docs/vofa-imu-calibration.md；软件验证及编译通过，待用户采集实机日志。

## 2026-11-01 下位机 UART10 v2 通信实现

根据上位机物理线路短测结果，MC02 使用 UART10（PE3 TX / PE2 RX）115200 8N1。已实现非阻塞字节流收发、随机启动会话、HELLO/ACK、100 Hz 角度调度、模式/设零状态与事件重发确认、CRC/长度/会话/序号校验、周期状态 ACK 和超时重连。复用 Correspond_Task；UART10 原键鼠入口旁路。C 协议代码与未修改的 Python 上位机软件对接通过，固件编译通过；尚未烧录或连接真实 MCU 线路。接线与 Watch 见下位机/RM_Ground_Template/Docs/uart10-link.md。保持 output_enabled=0，完整观测、COMMAND 执行和 RL 闭环待后续实现。本条更新下面历史记录中“MCU 串口尚未绑定”的状态。

## 2026-11-01 USB转TTL实际串口短测

使用用户已接好的电脑COM9与Pi /dev/ttyUSB0（两端CH340）完成物理UART短测，电脑模拟MCU。921600下收到95/120个角度包并出现25次CRC错误；115200下收到120/120个角度包、5个状态包，完成5次事件ACK，CRC错误、丢弃及拒绝均为0。当前线路初步联调采用115200 8N1无流控，未定位高波特率错误原因。发送端检查程序已支持UART，最终报告必须结合接收端日志，避免只凭ACK误判通过。结果见outputs/robot-link/v2-pc-pi-uart-115200.json。真实MC02接入、完整观测及控制执行仍待完成，未发送电机指令。

## 2026-11-01 v2上位机部署与短时通信联调

已读取通信交接文档与当前下位机实现，新增robot_link/protocol_v2.py、upper_v2.py及使用说明UPPER_V2.md。上位机部署至树莓派/home/robot/wheelleg/upper-v2-20261101，核对9个文件哈希；通过固件参考帧及必要本地检查，并完成约2秒Windows模拟MCU到树莓派的TCP短测：120个角度包、5个状态包、5次事件ACK，解析错误与拒绝均为0。结果见outputs/robot-link/v2-pc-pi.json。

当前为ACK_ONLY收包联调程序，不发送电机控制指令。v2角度已经是连续输出轴rad，上位机不再除减速比；采用新的竖直标定q_ref，四电机方向符号待实测填写。下位机已实现角度处理、设零状态和状态打包，但未绑定Pi串口及握手/ACK接收层，完整观测上传和RL执行尚未完成。Pi仅枚举到/dev/ttyAMA10，未确认其连接MC02；实际MCU串口、引脚和Pi设备名待确认，尚未完成真实UART或电机闭环实测。

## 2026-11-01 树莓派部署实测完成

已恢复SSH连接robot@192.168.5.3，将20261101-calibrated-pd-wheels真实策略部署至/home/robot/wheelleg/policy-20261101，并建立current-policy符号链接。14文件哈希核对、200组跨平台输出比对通过。纯ONNX中位耗时0.022556ms；30秒100Hz循环中标定换算＋观测＋推理＋缩放中位0.270370ms、最大0.399500ms，跳周期和完成超时均0。温度约55.4°C，throttled=0x0。详情见outputs/pi-deployment-20261101/README.md及pi-benchmark.json。此项覆盖实际策略在Pi上的计算周期，不包含真实传感器、网络/UART通信、MC02和电机控制；历史条目中的“Pi实际策略未部署”已由本条更新。

## 2026-11-01 新标定接口训练完成

已增加电机轴角度到模型关节角度的竖直工装标定换算与1024组一致性验证。工作模型取消被动关节角度限位；四关节PD保持原站姿，两轮PPO在旧最佳检查点基础上追加524,288步。新种子30回合验收完成率100%、合格率100%，最大漂移0.074m、航向变化3.589°。ONNX导出与数值/闭环检查完成。新目录 outputs/wheelleg-ppo/20261101-calibrated-pd-wheels，详见其中训练结果.md；实际电机方向与每次上电零点尚待实物标定。


## 2026-10-31 模型限位与标定更新

用户确认实物被动关节不存在导出模型中的 ±1.57 rad 限位。已取消工作场景 robot.ground-scene.xml 和 robot.motion-test.xml 中四个被动小腿关节的角度限制，并在生成脚本中持久化修正。主动关节角度、六路力矩限幅和闭环约束保留。大腿竖直参考 q_ref=[1.401378575435,-0.923092709642,0.923092709642,-1.401378575435] rad，101点运动学闭环及剩余角度限位检查通过；地面数值/接触及 Gymnasium 检查通过。详情见 outputs/vertical-calibration/README.md。历史训练模型和策略保留，未重新训练或对新场景完成旧策略验收；实机编码器方向与零点采样尚待标定。

更新日期：2026-10-29（Asia/Hong_Kong）。

本清单根据本机训练成果、树莓派部署记录、模型质量报告和通信程序检查汇总。2026-10-29尝试连接旧地址192.168.5.3的SSH超时；树莓派已安装环境的依据仍为2026-10-13部署记录。清单不记录密码。

## 当前阶段

Windows训练环境与树莓派推理环境均已搭建并有验证记录。轮足质量速改、固定机身小角度运动检查、自由机身地面场景均已完成。自定义Gymnasium环境已通过检查，PPO已实际训练两轮平衡；四关节由PD保持腿姿态，轮力矩由学习策略给出。当前处于平地仿真验证阶段，未控制实物。

## 硬件与系统

| 项目 | 已知配置 |
| --- | --- |
| 机器人 | 双五连杆闭环轮足；每腿两个关节驱动和一个轮驱动 |
| 关节电机 | 四个 DM3519，支持力矩控制；用户确认额定输出3.5N·m |
| 轮驱动电机 | 两个带减速箱的 M3508，C620驱动，轮子直连减速箱输出轴；用户给出的输出端额定扭矩约2.8N·m；电流到力矩系数尚待确认 |
| 下位机 | 达妙 MC02，STM32H7；具体固件和电机联调状态尚未核实 |
| 训练电脑 | Windows 11；Ryzen 9 7940HX；约 32 GB 内存；RTX 4070 Laptop 8 GB |
| 树莓派 | Raspberry Pi 5 Model B Rev 1.1，8 GB |
| 树莓派系统 | Debian 13 / Raspberry Pi OS，aarch64；Python 3.13.5 |
| 树莓派连接 | robot@192.168.5.3，主机名 wheelleg-pi；部署记录中 SSH 正常 |
| 树莓派项目目录 | /home/robot/wheelleg |

## 已完成

- [x] 确定 Windows 仿真训练、树莓派推理、MC02 执行底层控制的架构。
- [x] Windows Python 3.12.15 独立虚拟环境：`E:\RL\.venv`。
- [x] 安装并验证 MuJoCo、Gymnasium、Stable-Baselines3/PPO、CPU 版 PyTorch、TensorBoard、ONNX 和 ONNX Runtime。
- [x] 验证标准环境的物理运行、数值有效性与 MuJoCo 离屏渲染。
- [x] 完成标准 MuJoCo 倒立摆 PPO 训练：实际 50,176 步；保存后重新加载，10 个评估回合均达到 1,000 步上限。
- [x] 保存训练脚本、检查脚本、模型、评估结果、TensorBoard 日志和锁定依赖。
- [x] 树莓派建立独立虚拟环境，离线安装 NumPy 2.5.4、ONNX Runtime 1.31.0、pyserial 3.5；部署记录中 pip check 无冲突。
- [x] 树莓派合成 ONNX 网络（25→64→64→6）通过参考输出比对，最大绝对误差约 4.47e-08。
- [x] 树莓派合成网络推理计时：中位数 0.013981 ms，P95 0.014537 ms；仅包括网络推理。
- [x] 准备树莓派离线安装包与运行自检脚本；robot 用户已加入 dialout 组。
- [x] 收到五连杆轮足MJCF、STL、部件属性文件与称重表；原模型可编译，初始闭环装配位置误差约1e-9m。
- [x] 创建 `robot.mass-calibrated.xml`：按称重分组重算质量、质心和惯量，总质量从3.040kg调整为4.380kg，保留原模型。
- [x] 保存可编辑质量映射、重建脚本和说明；验证新模型可加载、惯量有效、仅惯性属性变化，并完成固定机身短时运行检查。
- [x] 用户已确认第一步模型外形核对无问题。
- [x] 完成固定机身四主动关节依次±5°运动的30秒自动检查。在独立测试模型中排除两对装配连接碰撞后，闭环误差最大0.020mm，跟踪误差最大0.358°，主动关节实际峰值力矩0.312N·m，无饱和；用户已确认动作符合实物。
- [x] 另建`robot.ground-scene.xml`：自由机身、地面、独立简化碰撞体、关节PD与轮端力矩接口。4秒数值与接触检查通过，两轮均接地；轮端±2.8N·m实际限幅及驱动方向验证通过。原质量速改模型和运动测试模型保留。
- [x] 制作训练/部署共用的18维观测接口草案、MC02状态数据示例、ONNX推理包装与离线演示。姿态坐标系、输入缩放、异常状态拒绝、输出限幅及MuJoCo适配共6项检查通过。演示模型固定输出零，不是轮足策略；UART实际协议、实时保护和下位机联调仍未实现。
- [x] 建立`wheelleg_rl/WheelLegBalanceEnv`：100Hz策略、1000Hz物理、18维共用观测、2维轮力矩动作、随机初始姿态、奖励、接地/倾倒/漂移等结束条件；Gymnasium接口、复位可重复性、无控制跌倒及机身碰地检查通过。
- [x] 实际运行多轮PPO训练，保存冻结模型、最佳与最终检查点、TensorBoard日志及评估。首轮学会短时平衡，但回放暴露慢速转向，后续加入航向指标及速度惩罚继续优化。
- [x] 选定第三轮最佳策略`20261019-225648/best_model.zip`：最终新种子30回合均完成10秒并通过当前任务条件；最大漂移0.274m、航向变化9.775°，仍有慢速漂移，尚非严格定点站立。
- [x] 导出实际轮足策略ONNX及最小推理包；1000个仿真状态最大动作数值误差6.71e-08，ONNX闭环30回合均通过当前10秒标准，离线状态推理通过。树莓派实测未完成。
- [x] 静态扫描现有下位机工程：STM32H723、Keil、FreeRTOS；可复用DM/DJI报文框架，但原底盘控制对象不同，板载IMU采集/INS未接入编译与调度，保护需重建。本轮未修改下位机代码，未编译或烧录。
- [x] 设计WheelLeg Link v1：固定二进制帧、帧头及整帧CRC16、会话号、序号、原始状态及两轮输出轴力矩，30ms状态引用有效期与虚拟输出故障锁存。
- [x] 建立电脑模拟MC02/树莓派策略端的TEST_ONLY程序，支持TCP及可选UART适配；17项协议检查及本机probe、坏帧重放、50ms过期回复拒绝、ONNX四场景已通过。准备独立ZIP与两机运行文档，程序不控制电机。

## 待完成或待核实

- [ ] 将实际轮足策略包传入树莓派并验证推理数值与完整控制周期。已有合成网络计时不能替代此项。
- [ ] 恢复电脑与树莓派连接，按`robot_link/README.md`完成两机probe、故障注入和ONNX测试，保存网络实测报告；本机TCP数据不能替代两机数据。
- [ ] MC02 固件、IMU 姿态估计、四个关节与两个轮驱动的反馈和指令接口联调；现有完成情况需要核实。
- [ ] 将新协议移植到MC02，完成树莓派与MC02的实际连接、串口枚举、DMA解析、时间戳、序号、校验及独立保护测试。Python参考协议和UART适配已建立，真实固件与UART链路尚未验证；部署记录仅发现`/dev/ttyAMA10`，不能据此认定MC02已连接。
- [ ] 核实CAD关节几何、零点与限位，确认内外小腿、法兰轴承数量、电池固定结构范围、板卡外壳称重口径；用整机称重独立复核。速改版保留约8.82g未称重小件的原估算，40个未分配CAD零件未补入几何。
- [ ] 进一步核实自由机身场景的碰撞体、有效轮半径、接触参数和电机动态；当前只建模机器人与地面碰撞，自碰撞关闭，未进行真实轮胎/电机辨识或完整动态性能验证。
- [ ] 后续开放腿部动作，训练完整腿轮协调，并加入合理的电机响应、延迟、噪声和参数变化。
- [ ] 下位机限幅、通信超时与保护状态验证，以及保护条件下的实物平衡测试。

## 网络情况

部署记录中 eth0 为 192.168.5.3/24、网关为 192.168.5.1，wlan0 未连接。访问 PyPI 的 DNS 解析超时；依赖已通过离线安装完成，因此该问题不阻塞已安装环境的局域网使用。需要在线更新时再排查网络和 DNS。

## 下一步优先顺序

1. 在当前轮足策略基础上增加传感器噪声、通信延迟、参数变化与扰动测试，核实电机动态与力矩到电流换算。
2. 同步完成MC02状态采集、关节PD和树莓派通信联调，以及下位机限幅、超时保护。
3. 在树莓派运行导出的实际策略，核对18维输入、动作方向和完整100Hz循环；通过保护检查后再做实物验证。

合成网络测试与倒立摆训练均不能作为真实轮足机器人已能平衡的证据。100 Hz 等策略频率仍需用实际模型、观测处理和通信的完整循环验证。

## 依据

- Windows 环境：`E:\RL\README.md`、`E:\RL\outputs\checks\environment-report.json`。
- Windows 策略评估：`E:\RL\outputs\InvertedPendulum-v5\seed-0\evaluation.json`。
- 树莓派部署说明：`E:\PI\deployment\README.md`。
- 树莓派实测备份：`E:\PI\deployment\pi-runtime-report.json`。
- 模型质量速改：`E:\RL\模型\local_mveopfa7_g1s23n_mjcf_stl\质量速改说明.md`、`mass_calibration_report.json`。
- 固定机身运动测试：同目录`固定机身运动测试说明.md`，`E:\RL\outputs\leg-motion\latest-report.json`。
- 自由机身地面场景：同目录`自由机身地面场景说明.md`，`E:\RL\outputs\ground-scene\latest-report.json`。
- 传感器到策略接口：`E:\RL\robot_interface\README.md`、`policy_spec.json`、`observation.py`。
- 轮足Gymnasium与PPO：`E:\RL\wheelleg_rl\README.md`、`E:\RL\outputs\wheelleg-env-check.json`、`E:\RL\outputs\wheelleg-ppo`。
- 轮足训练验收：`E:\RL\outputs\wheelleg-ppo\20261019-225648\训练结果.md`、`acceptance-evaluation.json`、`onnx-validation.json`。
- 上下位机协议与测试：`E:\RL\robot_link\README.md`、`frame_vectors.json`、`E:\RL\outputs\robot-link\local-checks`。
