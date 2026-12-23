# 轮腿机器人平衡与遥控行驶 · v3

双轮五连杆机器人，支持原地平衡、前后行驶、转向和松杆停车。控制策略在 MuJoCo 中用 PPO 训练，导出为 ONNX 后在树莓派上运行。STM32H723 负责四个关节的位置控制、两轮力矩输出和停机保护。

![MuJoCo 模型、实机五连杆和地面转向](docs/evidence/sim-to-real.jpg)

## 控制方案

实车调试时，六个电机直接做力矩控制容易出现轮子来回抖动、松手后持续后退的情况。v3 把四个关节的位置环放回下位机，策略每次只输出两个轮力矩和左右腿长。树莓派用五连杆逆运动学把腿长换算成四个关节目标角。

右摇杆控制前后速度和转向角速度。松杆时，控制器按加速度限制减速，继续累积这段路程。速度指令归零后，策略根据编码器和 IMU 估计的位置、航向误差维持停车点。

| 模块 | 实现 |
| --- | --- |
| [仿真与训练](wheelleg_rl/env.py) | MuJoCo、PPO，建模轮摩擦、执行延迟、传动间隙和质心偏差 |
| [观测与推理](robot_interface/observation.py) | 每帧 34 维，连续 5 帧共 170 维，策略输出 4 维 |
| [树莓派上位机](robot_link/ground_runtime.py) | 100 Hz 控制，串口 460800 baud，单轮力矩上限 0.8 N·m |
| [STM32 电控](下位机/README.md) | 四关节 PD，单关节力矩上限 3.5 N·m，检查遥控状态与指令时效 |

## 实车记录

2026 年 12 月 22 日做了五轮地面测试。最后一轮遥控行驶期间，树莓派在 **79.27 秒**内发送 **7,928 条 RUN 指令**，平均频率 **100.00 Hz**。五轮结束时都收到了输出关闭反馈。

| 轮次 | 首末 RUN 间隔 | 结束原因 |
| --- | ---: | --- |
| 1 | 0.39 s | 右轮转速达到 20.34 rad/s，触发轮速保护 |
| 2 | 未进入 RUN | 俯仰达到 20.08°，触发倾角保护 |
| 3 | 29.99 s | 到达 30 秒试验时限 |
| 4 | 83.02 s | 髋部控制反馈过期，指令参考超时 |
| 5 | 79.27 s | 收到停止请求，正常退出 |

### 第 5 轮的姿态与时序

| 指标 | 结果 |
| --- | ---: |
| 俯仰角均方根 | 2.26° |
| 俯仰角 / 横滚角绝对峰值 | 6.42° / 1.79° |
| RUN 发包间隔 P95 / 最大值 | 11.79 / 13.38 ms |
| 单帧控制计算耗时中位数 / P95 | 2.19 / 2.23 ms |
| 请求腿长与关节反馈反算腿长的均方根误差 | 0.93 mm |

日志里的 `infer_ms` 包括观测构造、ONNX 推理和关节目标换算。试车时没有外部定位，里程计只能估算路径误差，原地漂移还需要单独测量。[实车摘要](docs/evidence/field-summary.json) · [统计方法](robot_link/trial_report.py)

### 第 4 轮的停机过程

第 4 轮相邻 RUN 的最大间隔是 13.931 ms。最后一条 RUN 发出后，过了 **71.744 ms**，上位机才记录停机请求。第 5 轮正常停止时，这段间隔为 **5.688 ms**。

![第 4 轮和第 5 轮停机前 150 ms 的发包对比](docs/evidence/run-stop-timing.png)

第 4 轮同时记录了 `hip_control_stale` 和 `known_late_reference`。控制器判断源状态在指令到达时会超过 30 ms 有效期，停止发送 RUN。现有记录能确定保护触发的时间，延迟来源还需要主机调度和串口收发时间戳来定位。

<details>
<summary>查看第 4 轮回放截图和原始统计来源</summary>

![上位机发包、轮速、机身姿态、腿长与保护事件](docs/evidence/replay-timeout.png)

下载[五轮离线回放](docs/evidence/field-replay.html)并用浏览器打开，选择第 4 轮，点击 87.344 s 处的事件即可查看停机前后的反馈。实车采集时的策略名为 `pd-arc-left-refined`，模型和观测配置的 SHA-256 与 [v3 部署配置](deploy/ground_config.json)一致。

</details>

## 左弧停车仿真

前进左转时，速度和转向两个轴的回中顺序会影响停车位置。v3 保留基线策略的腿长输出，只在前进左转时融合另一套策略的轮力矩，并限制转向修正量。[策略融合代码](wheelleg_rl/arc_trial_candidate.py)

仿真设定前进速度 0.15 m/s、转向角速度 0.5 rad/s。每轮 30 秒，第 6 秒开始行驶，第 18 秒回中。分轴回中时，其中一轴提前 1 秒归零。每种工况用相同的 12 个种子分别测试基线和 v3，取最后 5 秒机身位置到指令参考位置的最大距离，再比较 12 轮中的最差值。

![三种回中顺序下，v3 和基线的最差停车误差对比](docs/evidence/arc-parking.png)

三种工况的最差停车误差下降 **26.5% 至 34.1%**。速度先回中时，误差从 12.46 cm 降至 8.21 cm。图中的 V7 是训练基线编号。以上结果来自配对仿真，实车还没有同条件对照。[仿真结果](docs/evidence/arc-simulation.json) · [指标计算](wheelleg_rl/evaluate.py)

## 运行

在仓库根目录执行。已有 Python 环境时，将 `RL_PYTHON` 指向对应的解释器即可。

```bash
python3 -m venv .venv
export RL_PYTHON="$PWD/.venv/bin/python"
"$RL_PYTHON" -m pip install -r requirements.in
./scripts/rl.sh watch --keyboard --continuous
```

W/S 前进和后退，A/D 转向，松键回中，Q 退出。以下命令分别运行 4 轮站立仿真和上位机离线校验。

```bash
./scripts/rl.sh evaluate --episodes 4
./scripts/rl.sh python -m robot_link.ground_control --config deploy/ground_config.json --validate-only
```

[仿真操作](docs/SIMULATION.md) · [训练与导出](docs/TRAINING.md) · [实车部署](docs/DEPLOYMENT.md) · [控制参数](docs/CONTROL.md) · [版本记录](CHANGELOG.md)
