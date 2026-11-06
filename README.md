# 轮足强化学习：仿真训练、V4 实车验证与 V5 预研

> 更新：2026-11-06  
> 当前阶段：**V4 已完成仿真与实车短时验证；V5 腿部 RL 只完成接口与可行性验证，尚未训练，不可上实车。**

| 项目 | 当前结果 |
|---|---|
| 仿真验收 | `20261106-actuator-rand`：15 种工况 × 30 回合全部合格 |
| 实车验证 | 2026-11-06 连续自由平衡 **57.5 s**，操作员正常停驱，无故障 |
| 当前问题 | 实车存在 **8 Hz** 力矩打满极限环，证据指向机械驱动链 |
| 观测演进 | V1–V3 **18 维** → V4 **21 维**（+航向/轮行程）→ V5 **25 维**（+髋目标回显） |
| 当前部署 | 树莓派 `/home/robot/wheelleg/upper-ground-actuator-rand-20261106` |
| 遗留项 | 8 Hz 机械问题；V5 训练与下位机支持；传感器噪声/固定延迟建模 |

## 项目一句话

两轮四关节轮足机器人：四个髋关节由 MC02 本地 PD 保持站姿，PPO 策略只输出两个轮子的输出轴力矩；策略在树莓派上 100 Hz 推理，通过 UART 460800（v2 / profile 5）发给 MC02，再经 CAN 驱动 DM3519 与 M3508+C620。仿真用 MuJoCo，训练用 Stable-Baselines3 PPO。

## 文档入口

- [PROGRESS.md](PROGRESS.md)：按时间倒序的完整进度、决策与证据。
- [HANDOFF_20261106.md](HANDOFF_20261106.md)：交接摘要、现场要点、下一步。
- [项目解析.md](项目解析.md)：项目验收视角的整体解析、风险与里程碑。
- [课设详细解析.md](课设详细解析.md)：课程设计/PPT 用的原理、奖励演化、调试案例与 17 页大纲。
- [wheelleg_rl/README.md](wheelleg_rl/README.md)：环境、训练、评估、ONNX 导出。
- [robot_interface/README.md](robot_interface/README.md)：18/21/25 维观测接口、单位与坐标系。
- [robot_link/README.md](robot_link/README.md)：上位机协议、地面控制、部署与检查。
- [下位机固件快照](下位机/RM_Ground_Template_20261106.zip)：当前固件源码 + 正式 HEX。

## 快速开始

在 PowerShell 中：

```powershell
Set-Location E:\RL

# 观看当前推荐策略（recommended-run.txt 已指向 20261106-actuator-rand）
.\.venv\Scripts\python.exe -m wheelleg_rl.watch

# 检查自定义环境
.\.venv\Scripts\python.exe -m wheelleg_rl.check_env

# 评估当前策略（30 回合，实测摩擦/惯量/延迟）
.\.venv\Scripts\python.exe -m wheelleg_rl.evaluate outputs\wheelleg-ppo\20261106-actuator-rand `
  --episodes 30 --wheel-friction measured --wheel-torque-cap 0.8 `
  --wheel-armature 0.0044 --control-delay measured

# 导出 ONNX
.\.venv\Scripts\python.exe -m wheelleg_rl.export_policy outputs\wheelleg-ppo\20261106-actuator-rand

# 再训练一轮（目录必须是新目录，train.py 不覆盖已有目录）
.\.venv\Scripts\python.exe -m wheelleg_rl.train --steps 4194304 --envs 14 --seed 41 `
  --learning-rate 5e-5 `
  --resume outputs\wheelleg-ppo\20261106-heading-v4\best_model.zip `
  --run-dir outputs\wheelleg-ppo\my-new-run
```

## 当前结果

### 仿真

当前基准 `outputs/wheelleg-ppo/20261106-actuator-rand`：

- 4.19M 步，14 环境，1808 s（约 30 min），best_model 在 3,997,700 步；
- 15 种工况 × 30 回合全部合格；
- 基准：俯仰 RMS 0.22°、漂移 0.067 m、航向最大 3.3°、力矩打满 0%；
- 最坏角（+15 ms、增益 1.25、间隙 1.5°）：俯仰 RMS 0.85°、打满 17%，仍合格；
- 零力矩对照：平均存活 0.62 s，PPO 10 s。

### 实车

- 2026-11-06：连续平衡 **57.5 s**，5748 条 RUN，控制周期中位 10.0 ms，推理中位 0.41 ms；
- 操作员双下正常停驱，无故障，IMU 未掉数据；
- 遗留：8 Hz 力矩打满（47–55%），俯仰峰峰值 2–4°，对减速箱/电机不友好；
- 传递函数证据：轮速/俯仰角速度在实物上随频率下降、多约 +20° 相位，指向机械驱动链柔性/间隙，不是延迟、IMU 或推理链路。

## 目录结构

| 目录/文件 | 作用 |
|---|---|
| `wheelleg_rl/` | Gymnasium 环境、PPO 训练、评估、ONNX 导出、回放 |
| `robot_interface/` | 仿真/实物共用观测、策略运行时、V1–V5 接口规格 |
| `robot_link/` | UART v2 协议、地面控制状态机、部署打包、检查脚本 |
| `model_tools/` | 质量标定、模型生成、姿态标定、方向迁移、模型查看 |
| `模型/` | MJCF/STL、质量校准、固定机身测试、自由机身地面场景 |
| `下位机/RM_Ground_Template/` | MC02 固件（独立 Git 仓库）；快照见 `RM_Ground_Template_20261106.zip` |
| `outputs/wheelleg-ppo/` | 训练轮次、检查点、评估、日志；当前推荐 `20261106-actuator-rand` |
| `outputs/robot-link/` | 实物日志、通信/摩擦/部署检查与部署证据 |
| `outputs/baselines/` | 冻结基准包（模型/ONNX/源码快照/哈希） |
| `logs/` | TensorBoard 事件日志 |
| `PROGRESS.md` | 全量进度记录 |
| `项目解析.md`、`课设详细解析.md` | 验收解析与课设 PPT 材料 |

> 2026-11-06 已把现有 `outputs/`、`logs/`、`模型/` 纳入 Git 归档；`.gitignore` 仍忽略 `outputs/` 和 `logs/`，以后新训练产生的新文件默认不会自动跟踪，避免仓库继续膨胀。

## 关键接口

| 项 | 值 |
|---|---|
| 观测 | V1–V3：18 维；V4：21 维；V5：25 维 |
| 18 维组成 | 重力 3 + 机体角速度 3 + 髋角 4 + 髋角速度 4 + 轮速 2 + 上一步动作 2 |
| V4 新增 | `heading_rad` 1 + `wheel_travel_rad` 2（缩放 1.0 / 0.1） |
| V5 新增 | 上一条髋 PD 目标偏移 4（缩放 2.0） |
| 动作 | V4：2 维轮力矩；V5：6 维（两轮力矩 + 四个髋目标偏移） |
| 动作缩放 | ×2.8 N·m；实车地面模式夹到 ±0.8 N·m |
| 策略/物理频率 | 100 Hz / 1000 Hz |
| 通信 | UART 460800 8N1，v2 / profile 5，100 Hz，30 ms 源期限 |
| 髋 PD | Kp 50 / Kd 0.8 / ±3.5 N·m / 1 kHz（MC02） |

## V5 预研状态

V5 只完成**接口设计、暖启动和可行性验证**：

- 观测 25 维、动作 6 维；
- 髋目标 = 站姿 + `a[2:6] × 0.5 rad`；
- 髋 PD 仍在 MC02 1 kHz 运行，不把关节力矩直接交给策略；
- 奖励增加 `-0.2·‖a_hip‖²`，动作变化惩罚同样作用于髋；
- 已验证髋范围、随机动作、噪声、暖启动和观测回显；
- **未训练**；MC02 COMMAND 帧还没有 4 个髋目标字段，`PolicyRuntime` 会拒绝 V5。

截止前**不要**把 V5 当作可部署结果。

## 下位机与固件快照

当前固件工程：`下位机/RM_Ground_Template/`（独立 Git 仓库）。

归档快照：[`下位机/RM_Ground_Template_20261106.zip`](下位机/RM_Ground_Template_20261106.zip)

- 357 个源码/工程/文档文件 + 正式 HEX；
- 6.15 MB；
- SHA256：`035fc68ed6ffa3919e5debd6ccc2bcd2a1ce60cf48a372289019b8d07df20af4`；
- 正式 HEX SHA256：`b17fedfbc58a66405f2de826fbd79a4576b87b759a529626ffcc845075d6953a`；
- 快照包含工作区改动，排除了 `.git`、`MDK-ARM/Build`、`Objects` 等构建产物；
- 快照内附 `SNAPSHOT_INFO.md` 和 `SHA256SUMS.txt`。

已删除无用的旧下位机目录 `dog_-leg_-hero_-drop_-shot`；当前只保留 `RM_Ground_Template`。

## 已知问题

1. **8 Hz 极限环**：仿真打满 0%，实车仍 47–55%；已排除延迟、IMU、推理、接触、横滚；下一步做堵轮空程、轮毂/被动关节晃量、架空正弦响应。
2. **V5 不可部署**：MC02 缺髋目标字段；髋电机动力学未辨识；训练未开始。
3. **sim2real 仍有差距**：传感器噪声、固定延迟模式、真实机械柔性/间隙未完全建模。
4. **可靠性**：IMU/USB 掉线曾导致停驱；长时重复性试验不足。

## 安装与复现

- Windows 11，Python 3.12；
- PyTorch CPU 版、MuJoCo 3.15、Gymnasium 1.4、Stable-Baselines3 2.9、ONNX Runtime 1.31；
- 依赖版本见 `requirements.in` / `requirements.lock.txt`；
- 首次安装：

```powershell
py -V:Astral/CPython3.12.15 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install torch --index-url https://download.pytorch.org/whl/cpu
.\.venv\Scripts\python.exe -m pip install -r .\requirements.in
```

> 使用 CPU 版 PyTorch 是刻意选择：网络只有 64×64，MuJoCo 主要吃 CPU；`torch.cuda.is_available()` 为 False 属正常现象。

## 标准倒立摆（历史）

项目最初用 `InvertedPendulum-v5` 验证 MuJoCo + Gymnasium + PPO 链路，`train_demo.py` 可完成训练、保存、重载和评估。该示例只证明环境与训练链路工作，不代表轮足能力：

```powershell
.\.venv\Scripts\python.exe .\train_demo.py
.\.venv\Scripts\python.exe .\train_demo.py --watch
```

## 官方参考

- MuJoCo Python：https://mujoco.readthedocs.io/en/stable/python.html
- Gymnasium MuJoCo：https://gymnasium.farama.org/environments/mujoco/inverted_pendulum/
- Stable-Baselines3 PPO：https://stable-baselines3.readthedocs.io/en/master/modules/ppo.html
- 自定义环境：https://stable-baselines3.readthedocs.io/en/master/guide/custom_env.html
- ONNX Runtime：https://onnxruntime.ai/docs/
