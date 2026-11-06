# 轮足站立平衡：Gymnasium 与 PPO

2026-11-01电机方向更新：当前推荐20261101-motor-directions-v2，四关节顺时针正、两轮逆时针正（均从输出轴看）。由此前已训练策略等价转换，无重新训练。详见[MOTOR_DIRECTIONS.md](../MOTOR_DIRECTIONS.md)。

本环境使用你们的三维五连杆轮足模型训练两轮平衡。四个关节由PD保持站立姿态，PPO输出两个轮子的输出轴力矩。这里没有人工平衡控制器替策略完成任务，也不连接实物。

## 新手先理解这个循环

`MuJoCo产生姿态和电机反馈 → 共用接口拼成18维观测 → PPO输出2维动作 → 换算成两轮力矩 → 物理模型前进10ms → 返回新观测和奖励`。

Gymnasium环境负责复位、执行动作和评分；PPO负责依据仿真数据更新网络。训练后观看时只做网络推理，网络权重不会继续更新。将来接实物时，用MC02上传的真实数据替换仿真状态，18维输入的顺序、单位、零点与缩放保持一致。

| 文件 | 主要作用 |
| --- | --- |
| `env.py` | `_obs()`取得共用观测，`reset()`初始化，`step()`施加力矩、运行物理并评分 |
| `train.py` | 建立并行环境、PPO学习、定期验证和保存检查点 |
| `evaluate.py` | 加载策略，以固定种子统计平衡、位移和转向 |
| `watch.py` | 在MuJoCo窗口回放已保存策略 |
| `export_policy.py` | 导出ONNX并验证数值及闭环效果 |
| `robot_interface/observation.py` | 仿真与未来实物共用的传感器到网络输入转换 |

当前只训练两轮，腿由PD保持姿态，因此不能理解为已经完成六电机腿轮协调训练。


## 2026-11-06 轮摩擦模型

`wheel_friction.py` 按 2026-11-05 架空实测给两轮加摩擦：粘住时为起转力矩（从实测值中抽取），转动时为分方向的动摩擦和粘滞。环境参数 `wheel_friction`：`none`（默认，与旧结果一致）、`measured`、`random`（每回合 ±25%）；`wheel_torque_cap_nm=0.8` 与实物地面模式一致。`train.py` 默认 `random` + 0.8 N·m 训练、`measured` 验收。检查命令：`python -m wheelleg_rl.check_wheel_friction`。另有 `wheel_armature`（轮系等效惯量，实测约 0.0045 kg·m²，train 默认 0.0044）和 `control_delay`（采样到力矩生效的延迟，实测中位 16 ms，见 `control_delay_20261106.json`，train 默认 measured）。复现结果见 PROGRESS.md 2026-11-06 和 `outputs/wheel-friction-sim/`。

带摩擦评估旧策略：

```powershell
.\.venv\Scripts\python.exe -m wheelleg_rl.evaluate outputs\wheelleg-ppo\20261102-body-gyro-v3 --wheel-friction measured --wheel-torque-cap 0.8 --output friction-evaluation.json
```

## 2026-11-01 新一轮训练

已完成新标定接口与取消被动关节限位后的PPO追加训练。目录 `E:\RL\outputs\wheelleg-ppo\20261101-calibrated-pd-wheels`，新种子30回合合格率100%。详见该目录的训练结果.md。下文2026-10-19结果为历史记录；实际推荐以 recommended-run.txt 为准。标定参考q_ref用于编码器换算，PD站立目标仍是模型角度0。

## 2026-10-19 历史训练结果

推荐目录：`E:\RL\outputs\wheelleg-ppo\20261019-225648`。第三轮追加训练524,288步，选用196,608步的最佳检查点。新种子验收30/30均完成10秒，并通过当前漂移<0.3m、航向变化<15°等条件；实测最大漂移0.274m、航向变化9.775°，仍有缓慢漂移。已导出ONNX并通过数值及闭环检查，未测试实物。

详细结果、训练曲线与限制见[训练结果.md](../outputs/wheelleg-ppo/20261019-225648/训练结果.md)。

## 常用命令

在Windows PowerShell进入项目：

```powershell
Set-Location E:\RL
```

检查环境：

```powershell
.\.venv\Scripts\python.exe -m wheelleg_rl.check_env
```

训练新的一轮（8进程、约52万策略步）：

```powershell
.\.venv\Scripts\python.exe -m wheelleg_rl.train --steps 524288 --envs 8
```

观看已选定的推荐模型（没有推荐记录时使用最近一轮）：

```powershell
.\.venv\Scripts\python.exe -m wheelleg_rl.watch
```

默认观看3回合，每回合最长10秒。窗口关闭或Ctrl+C结束。模型文件必须已经生成；该脚本不进行训练。

查看训练曲线：

```powershell
.\.venv\Scripts\tensorboard.exe --logdir .\logs\wheelleg --host 127.0.0.1 --port 6006
```

浏览器访问 http://127.0.0.1:6006 。训练期间只使用CPU，不实时渲染。进程数可按电脑负载调整，1进程也可运行。

## 环境定义

| 内容 | 当前设置 |
| --- | --- |
| 观测 | 18维，复用robot_interface/observation.py |
| 动作 | 2维，范围[-1,1]，乘2.8得到两轮输出轴N·m |
| 策略周期 | 10ms，100Hz |
| 物理周期 | 1ms，1000Hz，每次策略动作保持10个物理步 |
| 关节PD | Kp=50、Kd=0.8；四关节力矩限幅±3.5N·m |
| 轮力矩限幅 | ±2.8N·m，直接输出轴接口 |
| 每回合上限 | 10秒，1000策略步 |
| 初始状态 | 俯仰随机±3°，横滚随机±0.1°，小幅俯仰角速度 |
| 地面 | 平地，滑动摩擦系数暂取0.6 |
| 模型质量 | 当前速改版约4.38kg |

六自由度机身没有固定，仿真使用完整三维动力学和五连杆闭环。初始横滚范围很小，所以本轮主要验证前后平衡，不是侧向大扰动或复杂地形训练。

观测是：机身重力方向3、角速度3、关节角度4、关节速度4、轮速2、上一周期动作2。没有用仿真位置、地速或接触力作为策略输入。奖励与终止条件可以读取仿真真值。

`WheelLegBalanceEnv`继承Gymnasium Env：`reset()`返回观测与info；`step(action)`返回观测、奖励、terminated、truncated、info。时限结束使用truncated，跌倒等失败使用terminated。

## 奖励与失败

奖励鼓励存活和机身直立，惩罚水平速度、机身角速度、轮力矩、动作突变和水平漂移。每个策略步都计算奖励。v2加强转向角速度惩罚，v3将水平速度平方惩罚权重从1提高到20，以减少保持直立时向前漂移。当前源代码采用v3，具体实验以目录中的配置与环境快照为准。

训练使用固定缩放，不额外使用VecNormalize；因此导出的模型与传感器接口可共享相同的18维输入。网络为两层各64个神经元，actor与critic分别建网。默认学习率1e-4；继续训练时可指定更小学习率，例如：

```powershell
.\.venv\Scripts\python.exe -m wheelleg_rl.train --steps 524288 --envs 8 --learning-rate 0.00005 --resume "E:\RL\outputs\wheelleg-ppo\某一轮\best_model.zip"
```

`--steps`是本次追加的总策略采样步数，包含所有并行环境。每步对应10ms，但并行仿真通常快于真实时间。继续训练会新建目录，不覆盖输入检查点。模型能够保持直立后，增加训练步数仍可能使表现退步，因此观看和导出优先使用独立验证选出的best_model。

以下情况结束回合：

- 任意非轮子碰撞体接地，包括机身、腿杆或电机外壳。
- 俯仰或横滚绝对值超过20°。
- 相对复位位置的水平位移超过1m。
- 任一轮关节速度超过100rad/s。
- 闭环连接误差超过5mm。
- 数值异常或MuJoCo运行警告。

轮速100rad/s是当前仿真数值/任务边界，不是依据M3508实际力矩转速曲线建立的电机规格；后续应使用真实电机数据替换。机身碰地直接算失败，因此策略不能靠外壳或腿撑地获取站立奖励。

## 训练输出

每次运行建立独立的`outputs/wheelleg-ppo/时间戳`目录，不覆盖之前训练：

- `model/robot.xml`和`model/meshes`：该轮训练冻结的模型与网格。
- `policy_spec.json`：该轮训练使用的18维接口与固定缩放。
- `env-source.py`、`config.json`：环境源代码快照及主要训练配置。
- `source/`：v3起保留该轮训练脚本与共用观测模块源码。
- `zero-torque-baseline.json`：无平衡控制、两轮零力矩的独立基准。
- `best_model.zip`：按验证合格率、10秒完成率、平均回报依次排序选出的检查点。
- `latest_model.zip`、`final_model.zip`：最近验证时和训练结束时的模型。
- `training-history.json`：约每65,536步的固定验证集结果。
- `evaluation.json`：训练后加载最佳检查点，在另一组种子上评估30回合。
- `worker-*.monitor.csv`：各仿真进程的回合记录。

`outputs/wheelleg-ppo/latest-run.txt`记录最近一次运行路径；`recommended-run.txt`记录已评估后选定的推荐目录。`watch --run "具体目录"`可观看其他实验。验证集种子从20000开始，训练结束测试种子从10000开始；多轮根据测试结果调参后，这组种子只能作为开发测试，最终另留新种子做一次验收。

评估既报告回报，也报告存活时间、10秒完成率、俯仰RMS、最大漂移、航向变化和结束原因。v2“合格平衡”定义为：完成10秒、俯仰角RMS小于5°、最大水平漂移小于0.3m、航向变化小于15°。这个定义只针对本轮仿真任务。首轮v1未包含航向指标，在回放中发现慢速转向后新增该指标，因此不能把v1与v2合格率当作完全相同的标准比较。

手动评估某一训练目录：

```powershell
.\.venv\Scripts\python.exe -m wheelleg_rl.evaluate "E:\RL\outputs\wheelleg-ppo\具体时间戳目录" --episodes 30
```

`--pitch-range 5`可检查初始俯仰±5°的额外工况，该范围比当前训练范围更大。不要把默认±3°的测试结果推广到任意姿态。

## 导出ONNX

```powershell
.\.venv\Scripts\python.exe -m wheelleg_rl.export_policy "E:\RL\outputs\wheelleg-ppo\具体时间戳目录"
```

导出确定性actor，包含动作裁剪，不导出随机采样或价值网络。输出为float32 `[1,2]`，输入为float32 `[1,18]`。脚本比较PyTorch与ONNX数值输出，再使用ONNX进行同一组种子的完整闭环评估。

`deployment`目录包含ONNX、对应接口配置、最小推理模块、样例状态及离线推理脚本。该包不含串口收发、超时保护或C620电流换算；不能直接驱动实物。

## 能说明什么

本任务可验证当前近似仿真模型下是否能通过学习实现短时平地平衡。质量分布、碰撞体、摩擦、PD参数和电机动态仍有近似；自碰撞关闭，未完成真实电机转速/温升/电流辨识，也没有通信延迟、传感器噪声和外力扰动随机化。本轮通过后，下一阶段应增加这些现实误差并扩大测试，再考虑保护条件下的实物验证。
