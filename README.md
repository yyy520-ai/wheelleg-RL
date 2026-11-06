# 轮足强化学习：Windows 训练环境

本项目已跑通标准倒立摆，并建立你们双五连杆轮足模型的Gymnasium环境与PPO训练流程。轮足策略控制两轮力矩，四个关节由PD保持选定腿姿态。当前成果属于近似模型下的平地仿真验证，尚未接入实物。

## 轮足PPO入口

详细说明见 [wheelleg_rl/README.md](wheelleg_rl/README.md)，项目进度见 [PROGRESS.md](PROGRESS.md)。以下命令在PowerShell运行：

```powershell
Set-Location E:\RL
# 观看已评估后推荐的轮足策略
.\.venv\Scripts\python.exe -m wheelleg_rl.watch
# 检查自定义环境
.\.venv\Scripts\python.exe -m wheelleg_rl.check_env
# 从头训练一轮，8个并行环境
.\.venv\Scripts\python.exe -m wheelleg_rl.train --steps 524288 --envs 8
```

训练输出位于`outputs/wheelleg-ppo/时间戳`，包含冻结模型、策略检查点、独立评估和日志。推荐目录由`recommended-run.txt`记录；最新启动目录由`latest-run.txt`记录。以下标准倒立摆章节保留供学习和环境复现。

## 电脑与树莓派通信测试

已设计WheelLeg Link v1二进制协议，并准备独立测试程序，详见[通信协议与两机测试步骤](robot_link/README.md)。先用局域网TCP测试，再沿用相同帧到UART。电脑模拟MC02、树莓派返回测试/ONNX力矩，程序不发送电机指令。

```powershell
Set-Location E:\RL
# 打包可复制到树莓派的程序、冻结策略及接口
.\.venv\Scripts\python.exe -m robot_link.make_bundle
# 先在本机检查协议和TCP收发
.\.venv\Scripts\python.exe -m unittest robot_link.test_protocol -v
.\.venv\Scripts\python.exe -m robot_link.self_test
```

测试包位于`outputs/robot-link-test.zip`。本机测试通过不代表树莓派网络或UART已经验证；2026-10-29检查旧地址192.168.5.3的SSH连接仍超时。

## 已选择的工具

| 工具 | 用途 |
| --- | --- |
| Python 3.12 独立虚拟环境 | 隔离项目依赖 |
| MuJoCo | 刚体动力学、接触和约束仿真 |
| Gymnasium | 统一观测、动作、奖励、复位接口 |
| Stable-Baselines3 / PPO | 收集仿真数据和训练策略 |
| PyTorch CPU | 神经网络计算 |
| TensorBoard | 查看训练曲线 |
| ONNX / ONNX Runtime | 为后续模型导出和推理准备依赖 |

使用 CPU 版 PyTorch。`torch.cuda.is_available()` 为 False 是这套配置的正常结果，不表示 RTX 4070 显卡故障。常规 MuJoCo 仿真使用 CPU；后续是否改用 GPU，应根据实际训练速度评估。

本机：Windows 11、Ryzen 9 7940HX（16 核 32 线程）、约 32 GB 内存、RTX 4070 Laptop（8 GB 显存）。

## 本次验证结果

2026-10-12 完成安装和运行验证：

| 项目 | 结果 |
| --- | --- |
| Python | 3.12.15 |
| PyTorch | 2.14.1+cpu |
| MuJoCo | 3.15.0 |
| Gymnasium | 1.4.0 |
| Stable-Baselines3 | 2.9.0 |
| TensorBoard | 2.21.0 |
| ONNX / ONNX Runtime | 1.23.2 / 1.31.0 |
| pip 依赖检查 | 无冲突 |
| CartPole 与 MuJoCo 物理运行 | 通过 |
| MuJoCo 离屏渲染 | 通过 |
| ONNX Runtime CPU 推理 | 通过 |
| TensorBoard 事件日志读取 | 通过，49 个记录步点 |
| PPO 训练 | InvertedPendulum-v5，实际 50,176 步 |
| 保存模型后重新加载评估 | 10 回合，每回合均达到 1,000 步上限 |

评估平均回报为 1,000，标准差为 0。这是标准倒立摆上的结果，只证明当前环境与示例训练链路工作正常。完整输出见 `outputs\InvertedPendulum-v5\seed-0\evaluation.json`；训练日志见 `outputs\mujoco-training.log`。

## 日常使用

在 PowerShell 中先进入项目目录：

```powershell
Set-Location E:\RL
```

以下命令直接使用虚拟环境中的 Python，不需要激活环境，也不需要更改 PowerShell 执行策略。

### 1. 检查环境

```powershell
.\.venv\Scripts\python.exe .\check_env.py
```

检查两个环境的观测与动作接口、100 步物理运行、数值有效性，以及 MuJoCo 离屏渲染。检查报告和截图保存到 `outputs\checks`。

标准 MuJoCo 倒立摆的动作范围为 [-3, 3]，检查时 SB3 会提示建议使用 [-1, 1] 的归一化动作范围。这是通用建议，检查仍能通过；后续自定义轮足环境应明确动作归一化和物理量缩放。

### 2. 训练连续动作 MuJoCo 倒立摆

```powershell
.\.venv\Scripts\python.exe .\train_demo.py
```

默认环境是 `InvertedPendulum-v5`，策略控制滑块上的连续力，让摆杆保持直立。默认训练请求为 50,000 步，PPO 按完整批次收集数据，实际步数会略多。

脚本执行：创建环境 → PPO 训练 → 保存模型 → 重新加载模型 → 独立评估 10 回合。训练时不实时绘图，以减少开销。

输出保存在 `outputs\InvertedPendulum-v5\seed-0`：

- `ppo.zip`：训练检查点。
- `evaluation.json`：评估回报、回合长度和训练步数。
- `train.monitor.csv`：训练期间的回合记录。
- `trained-preview.png`：加载后的策略在仿真中运行的截图。

同一环境、同一种子的再次训练会覆盖对应模型、评估文件和回合记录。需要保留另一次实验时，可使用不同的 `--seed`。

### 3. 观看保存后的模型

```powershell
.\.venv\Scripts\python.exe .\train_demo.py --watch
```

该命令只加载已保存的模型进行推理。结束时在 PowerShell 中按 Ctrl+C。

### 4. 查看训练曲线

```powershell
.\.venv\Scripts\tensorboard.exe --logdir .\logs --host 127.0.0.1 --port 6006
```

打开浏览器访问 http://127.0.0.1:6006 。停止服务时按 Ctrl+C。

启动时若提示未安装 TensorFlow，本项目使用 PyTorch，常规训练标量曲线仍可正常显示，不需要额外安装 TensorFlow。

- `rollout/ep_rew_mean`：最近训练回合的平均回报。
- `rollout/ep_len_mean`：最近训练回合的平均长度。
- `time/fps`：采样与训练的综合速度。

倒立摆回合越长，通常表示保持平衡越久。仍需结合独立评估判断效果。这个示例每回合上限为 1,000 步。

### 5. 可选：训练离散动作倒立摆

```powershell
.\.venv\Scripts\python.exe .\train_demo.py --env CartPole-v1
.\.venv\Scripts\python.exe .\train_demo.py --env CartPole-v1 --watch
```

CartPole 只选择向左或向右推，与轮足连续电机控制的接口不同，主要用于理解强化学习。

### 6. 修改训练长度或随机种子

```powershell
.\.venv\Scripts\python.exe .\train_demo.py --steps 100000 --seed 1
```

## 安装与复现

`requirements.in` 是直接依赖列表，`requirements.lock.txt` 记录本次实际安装的全部版本。

首次安装路线：

```powershell
py -V:Astral/CPython3.12.15 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install torch --index-url https://download.pytorch.org/whl/cpu
.\.venv\Scripts\python.exe -m pip install -r .\requirements.in
```

在另一台 Windows x64 机器上，先创建 Python 3.12 环境，再按锁定版本复现：

```powershell
python -m pip install -r requirements.lock.txt --extra-index-url https://download.pytorch.org/whl/cpu
```

锁定文件针对本次 Windows 环境；不要直接拿它在树莓派安装。树莓派只需要目标平台的推理依赖和实际策略。

## 接入你们的轮足机器人

已知选型：双五连杆、四个 DM3519 关节电机、两个带减速箱的 M3508 轮驱动电机及C620、树莓派 5、MC02 下位机。轮端电流与输出轴力矩的换算系数仍需确认。

已收到CAD导出的五连杆MJCF，并于2026-10-19生成质量速改版。模型位于 `模型\local_mveopfa7_g1s23n_mjcf_stl\robot.mass-calibrated.xml`，总质量约4.380kg。详细映射、近似项和验证结果见同目录 `质量速改说明.md`。

查看速改版：

```powershell
.\.venv\Scripts\python.exe .\model_tools\view_model.py
```

已在该模型基础上建立自由机身训练场景和自定义Gymnasium环境，18维观测、2维轮力矩动作、奖励与复位规则已实现，代码位于`wheelleg_rl`。

第一版控制任务：关节 PD 保持选定腿姿态，策略输出两轮力矩。确认三维平衡后，逐步开放腿部动作。关节 PD、力矩限幅、轮力矩到电流的映射、策略周期和延迟需在仿真与实物中保持一致。

质量速改版本身仍保留原固定机身配置。其后已另建固定机身运动测试模型和自由机身地面场景，原模型均保留。轮足PPO已实际进行训练；部分零件归属及总成内部质量分布仍为近似，尚未完成电机动态辨识与实物验证。最新状态见 `PROGRESS.md`。

固定机身四关节运动测试（约30秒）：

```powershell
.\.venv\Scripts\python.exe .\model_tools\test_leg_motion.py
```

自由机身地面接触检查（约4秒，轮子零力矩，无平衡控制，会倾斜/机身碰地）：

```powershell
.\.venv\Scripts\python.exe .\model_tools\test_ground_scene.py
```

地面场景六路均为输出轴力矩接口，关节±3.5N·m、轮端±2.8N·m；采用简化机器人-地面碰撞体，未启用自碰撞。详细说明见模型目录的`自由机身地面场景说明.md`。

传感器状态转18维观测、ONNX推理与两轮力矩缩放的离线演示：

```powershell
.\.venv\Scripts\python.exe .\robot_interface\demo_sensor_to_policy.py
```

该演示读取样例状态，网络固定输出零，不是平衡控制器，也不发送电机指令。状态字段、单位、坐标系、训练部署共用方式及后续通信要求见`robot_interface\README.md`。

## 官方参考

- MuJoCo Python：https://mujoco.readthedocs.io/en/stable/python.html
- Gymnasium MuJoCo 倒立摆：https://gymnasium.farama.org/environments/mujoco/inverted_pendulum/
- Stable-Baselines3 PPO：https://stable-baselines3.readthedocs.io/en/master/modules/ppo.html
- 自定义环境：https://stable-baselines3.readthedocs.io/en/master/guide/custom_env.html
- ONNX Runtime：https://onnxruntime.ai/docs/
