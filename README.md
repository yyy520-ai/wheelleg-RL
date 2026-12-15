# 轮足强化学习：仿真训练、遥控移动与腿部动作 v2

## 系统：ubuntu22.04LTS

更新：2026-12-16

当前阶段：profile 9 站立、遥控移动与腿部动作链路已接通；最新±5mm动作版本已完成训练、独立仿真和ONNX导出，尚无完整实车验收记录。部分行驶、停车与起停指标仍未通过。

| 项目 | 当前结果 |
| --- | --- |
| 当前版本 | `dance-profile9-20261216`，唯一保留模型来源 `pd-dance-20261215-122737` |
| 仿真验收 | 站立16回合×30秒全部通过；9类腿部动作×16回合，共144回合全部通过 |
| 动作效果 | 每腿参考最大±5mm，周期6–10秒；同步升降与左右交替升降 |
| 实车验证 | 早期profile 9站立/行驶版本收到完全松手、约2–3cm往返并回原点的反馈；本次动作v2仍待实车确认 |
| 当前问题 | 部分转弯、弧线停车和低速起停未通过；机构回差、干涉、承载跟踪和温升待实测 |
| 观测演进 | 18维 → V4 21维 → V5预研25维 → 行驶27/29维＋历史 → 当前33维×5帧＝165维 |
| 当前部署来源 | 训练检查点 `checkpoints/latest/`；树莓派模型与配置 `deploy/` |
| 当前验收等级 | `standing_sim_candidate`；`dance_ready=true`；`baseline_preservation_passed=true`，均为仿真结论 |

## 项目一句话

两轮四关节的双五连杆轮足机器人：PPO输出两个轮子的输出轴力矩和左右腿长目标，上位机通过逆运动学转换为四关节位置目标；树莓派使用ONNX Runtime在100Hz下推理，通过UART 460800（v2 / profile 9）发给MC02/H7，再经CAN驱动DM3519与M3508+C620。四关节由MCU本地PD跟踪，仿真使用MuJoCo，训练使用Stable-Baselines3 PPO与CUDA。

当前是“轮端力矩＋腿长目标＋关节PD”的混合控制。六个电机都参与控制，RL动作维度为4，物理下传字段是两轮力矩和四关节目标角。

## 文档入口

| 文档 | 内容 |
| --- | --- |
| [CHANGELOG.md](CHANGELOG.md) | 以2026-11-06初版README为基线的迭代说明：改了什么、加了什么、哪些旧路线已退出 |
| [docs/TRAINING.md](docs/TRAINING.md) | GPU环境、继续训练、独立评估、选模与ONNX导出 |
| [docs/SIMULATION.md](docs/SIMULATION.md) | MuJoCo回放、部署ONNX验证、键盘和镜头操作 |
| [docs/DEPLOYMENT.md](docs/DEPLOYMENT.md) | 电控构建、树莓派传送、串口检查、标定与实机运行 |
| [docs/CONTROL.md](docs/CONTROL.md) | 观测、单位、腿长/残差映射、遥控与通信约束 |
| [下位机/README.md](下位机/README.md) | H7工程、参数、构建与烧录入口 |
| [checkpoints/latest/acceptance.json](checkpoints/latest/acceptance.json) | 最新模型各场景验收结论和失败指标 |
| [评估摘要](checkpoints/latest/evaluation-summary.json)、[配对摘要](checkpoints/latest/parking-comparison-summary.json) | 独立仿真数值与初始化策略对比 |

旧PROGRESS、HANDOFF、重复模块README、测试源码和原始日志已从当前发布移除；当前入口以上表为准。

## 快速开始

以下在Ubuntu克隆/解压后的项目根目录执行，本机路径为 `/home/y/rl`。已有 `.venv-gpu` 时直接指定解释器：

```bash
export RL_PYTHON="$PWD/.venv-gpu/bin/python"

# 观看最新部署ONNX，用键盘操作5mm动作
./scripts/rl.sh watch --run checkpoints/latest \
  --engine onnx --viewer image --keyboard --continuous \
  --episode-seconds 120 --travel-limit 5 \
  --motion-amplitude-mm 5 --motion-period 6 \
  --camera-distance 0.45 --camera-fixed-height

# 校验实机模型与配置，不打开串口、不驱动电机
./scripts/rl.sh python -m robot_link.ground_control \
  --config deploy/ground_config.json --validate-only --leg-motion remote \
  --motion-amplitude-mm 3 --motion-period 6 --motion-duration 12

# 独立评估站立：16回合，重放保存的随机化范围
./scripts/rl.sh evaluate checkpoints/latest \
  --episodes 16 --seed 152000 --randomized --workers 4

# 导出到新目录，并核验PyTorch/ONNX数值与闭环表现
./scripts/rl.sh export checkpoints/latest \
  --output-dir outputs/export-latest --validation-episodes 4

# 从当前best再训练一轮，输出目录自动按时间命名
./scripts/train-night.sh --init-run checkpoints/latest --device cuda \
  --steps 33554432 --max-train-hours 8 --envs 8 --n-steps 2048
```

训练目录不覆盖已有run，导出/打包也拒绝覆盖已有目标。完整后台命令、学习率与日志查看见训练说明。`OVERNIGHT_COMPLETE`表示训练、独立评估、导出和打包全部结束，合格情况仍看验收文件。

点击仿真窗口并使用英文输入法：W/S前后、A/D转向；松开回中；站稳5秒后按1同步升降、2左右交替，0取消，空格回中并取消动作，R重置，P暂停，Q退出。窗口显示左右腿参考/实际毫米偏移。`--travel-limit`为相对指令路径的误差门限，不是总行程。

当前回放后端是MuJoCo，支持PPO或部署ONNX；尚未接入第二种物理引擎。

## 当前结果

### 仿真

当前唯一保留模型原run：`pd-dance-20261215-122737`，已迁入 `checkpoints/latest/` 与 `deploy/`，不需要旧outputs目录即可使用。

- 实际16,777,224步，约8.1小时，达到训练时间预算后正常结束；请求上限为33,554,432步。
- 8个采样环境，每环境每轮2048步；PPO使用CUDA，MuJoCo采样与多数评估运行在CPU。
- 独立站立16回合×30秒全部通过，平均最大漂移1.72cm，最坏2.45cm，平均俯仰RMS约1.49°。
- 腿部动作9类×16回合全部通过，覆盖5mm同步/交替、不同周期、3mm小幅、平滑取消和推杆中断。
- 动作场景最坏腿长RMSE约0.995mm，幅度比例约0.954–1.011，双轮接地比例全部为100%；最坏路径漂移约4.05cm。
- 这些独立回合的关节峰值力矩约1.55N·m，饱和比例为0%。
- PyTorch/ONNX数值检查8000样本，最大动作误差约8.94e-8。

**本轮选中actor与初始化actor相同，没有选出更优网络。** 扩大的动作能力来自参考轨迹、扩展IK与残差映射；`baseline_preservation_passed=true`表示本轮同种子基线保护通过，不表示已经解决全部行驶问题。

目前整体等级为 `standing_sim_candidate`。部分反向停车、转向、弧线及低速起停仍未满足完整门槛，不能把动作验收通过当作全场景移动合格。

### 实车

- 初版README记录：2026-11-06的V4曾连续自由平衡57.5秒，5748条RUN，控制周期中位10.0ms、推理中位0.41ms，操作员正常停驱；当时仍存在约8Hz力矩打满现象。
- 后续profile 9站立/行驶版本收到完全松手、约2–3cm往返并回原点的反馈，操作者认为效果良好；这些反馈属于当时的实车版本和场景。
- 当前±5mm动作v2已完成仿真、ONNX和配套通信链路验证，**没有这版完整实车验收记录**，发布文件保留 `hardware_tested=false`。
- 首轮实机从±3mm、6秒周期、12秒动作窗口的同步升降开始，确认承载跟踪与重复性后再考虑交替和5mm。

11月6日的时序和8Hz结果来自初版历史记录，原日志已清理，本次未重新复算，也不能据此断定当前版本仍存在相同问题。

## 目录结构

| 目录/文件 | 作用 |
| --- | --- |
| `wheelleg_rl/` | Gymnasium环境、PPO、课程/奖励、评估、验收、ONNX导出与回放 |
| `robot_interface/` | 仿真/实物共用观测、历史、IK、腿部参考与策略运行时 |
| `robot_link/` | UART v2、上位机状态机、遥控、现场检查、摩擦采集与日志分析 |
| `model_tools/` | 质量标定、当前模型生成、姿态/载荷诊断和模型查看 |
| `模型/` | MJCF/STL、质量表、质量映射和当前自由机身地面场景 |
| `calibration/` | 当前使用的实测轮摩擦参数 |
| `下位机/` | H7生产源码、Keil工程、驱动、构建脚本与原许可证 |
| `checkpoints/latest/` | 唯一best权重、spec、训练配置、模型快照、验收与摘要 |
| `deploy/` | 配套ONNX、spec、验收与ground_config配置 |
| `scripts/` | Python入口、默认v2整夜训练与源码打包 |
| `docs/` | 当前部署、训练、仿真、控制和发布说明 |
| `outputs/` | 新训练、现场日志与发布包的本地生成目录，Git忽略 |
| `README.md`、`CHANGELOG.md` | 当前总览与从初版到现在的迭代说明 |

本次只保留一个best检查点和一个ONNX。模型生成源与检查点物理快照用途不同，均保留；旧训练轮次、initial/latest/final副本、旧发布包、原始日志、测试源码/夹具/向量及失效入口已删除。

本机Python环境 `.venv-gpu`不随源码发布。旧Git历史没有改写；若希望Gitee只包含最新版，可用源码包解压后新建仓库，避免把历史大文件一起推送。

## 关键接口

| 项 | 当前值 |
| --- | --- |
| 硬件 | 双五连杆、四个DM3519、两轮M3508+C620、树莓派与MC02/H7 |
| 观测 | 33维×5帧＝165维，历史按旧到新；训练可选5–10帧，改帧数需重新训练 |
| 每帧29维基础 | 重力3＋角速度3＋关节角4＋关节速度4＋轮速2＋上次轮力矩2＋航向误差1＋编码器路径误差2＋上次关节目标4＋前后/转向指令2＋平面路径误差2 |
| 动作参考新增 | 左右腿参考长度偏移2＋参考速度2，共4维 |
| RL动作 | 4维：右轮力矩、左轮力矩、右腿长残差、左腿长残差 |
| 轮动作缩放 | ×2.8N·m，部署再限制到±0.8N·m |
| 腿长目标 | 标称＋参考偏移＋归一化残差×8mm；参考最大±5mm |
| IK | 标称腿长右85.61mm、左85.69mm，表范围各自±13mm |
| 姿态定义 | 腿长为髋轴中点到轮轴的机体XZ平面距离，不等同机身离地高度 |
| 策略/仿真物理频率 | 100Hz / 1000Hz |
| 通信 | UART 460800 8N1，v2 / profile 9，100Hz，30ms源期限 |
| 完整状态/命令 | 238字节 / 74字节，命令下传两轮力矩与四关节目标角 |
| 四关节PD | Kp50、Kd0.8、力矩±3.5N·m、目标角±0.5rad、目标变化率1rad/s |
| 运行保护 | 默认30秒；启动倾角3°，运行倾角20°、轮速20rad/s及失联/TTL/反馈故障停机 |

平面里程计由编码器速度和IMU航向积分，不向策略提供仿真真实位置。轮径、打滑和航向误差会累积，当前回中保持不等于绝对定位。

## 腿部动作 v2 状态

相比初版的V5预研，本版已经具备完整训练、下位机位置命令、反馈、ONNX与遥控执行链路；腿部采用左右腿长两个目标，经IK变为四关节目标。

- 动作契约 `leg_motion_reference_v2`，动作schema为 `wheel_torque_leg_reference_residual_v2`。
- 同步升降 `heave`：两腿同相；交替升降 `sway`：左右反相。
- 每腿参考最大±5mm，腿长往返约1cm，周期6–10秒；参考外仍有固定±8mm策略修正范围。
- 原IK区间插值保留，零参考时继承actor的物理输出一致；有动作时按v2映射执行。
- 进入RUN先站稳5秒，满足姿态、轮速与指令回中门控，动作通过2秒平滑包络进入/退出。
- 验收同时检查幅度、腿长/横滚误差、双轮接地、关节负载和独立停车保护；静止不动不能算动作通过。

当前保留的检查点和ONNX是一套v2产物，必须成套使用spec。继续训练入口默认启用舞蹈课程；扩大到5mm以上需要更新工作空间、契约并重新训练验收。

## 下位机与部署包

电控工程位于 `下位机/MDK-ARM/RM_Ground_Template.uvprojx`，目标STM32H723。生产源码、驱动、RTOS、DSP、启动文件与链接脚本均保留，当前发布不附旧HEX。

- 2026-12-13修复222字节发送缓存无法容纳238字节完整状态的问题。
- 遥控模式标志、epoch、通道、帧龄与序号统一取临界区快照，帧长有编译约束。
- 本次v2动作兼容此前配套profile9固件，新IK表目标最大约±0.255rad，在现有限制内。
- 需要更新固件时，在Windows用 `Scripts/build.ps1`全量Rebuild并烧录新HEX；已经跑通的配套profile9可先沿用。
- 本次整理和主机验证不等于重新完成Keil目标构建、烧录或实车验收。

本地发布产物为 `outputs/releases/wheelleg-latest-gitee.zip`（完整源码）和 `outputs/releases/upper-dance-latest.zip`（树莓派部署包）。从干净源码重新生成上位机包：

```bash
mkdir -p outputs/releases
./scripts/rl.sh python -m robot_link.make_ground_bundle \
  --policy-dir deploy/policy --config deploy/ground_config.json \
  --output outputs/releases/upper-dance-latest.zip
```

已有包会拒绝覆盖，换新文件名即可。源码包内SOURCE_MANIFEST.json提供逐文件SHA256；模型来源和哈希见 [provenance.json](checkpoints/latest/provenance.json)。传送、解压和Windows构建的完整命令见部署说明。

## 实机运行与遥控

树莓派先进入部署包解压目录，例如 `~/wheelleg-dance-latest`。保持OFF，执行通信检查：

```bash
~/wheelleg/.venv/bin/python -m robot_link.check_link \
  --profile 9 --serial /dev/ttyUSB0 --seconds 10
```

必须收到 `communication_ok=true`、约100Hz完整状态且解析错误为0；只有ACK、status或串口灯闪不算完整通信。按已有机械零位流程完成有效标定后，首次运行：

```bash
~/wheelleg/.venv/bin/python -m robot_link.ground_control \
  --config ground_config.json --run --leg-motion remote \
  --motion-amplitude-mm 3 --motion-period 6 --motion-duration 12
```

| 遥控操作 | 功能 |
| --- | --- |
| 顶部左右三挡开关双下 | OFF，停止输出 |
| 顶部左中、右下 | ZERO，在正确机械零位按流程校准 |
| 顶部左下、右中 | RL模式 |
| 右摇杆上下ch[1] | 前后速度，回中减速停车 |
| 右摇杆左右ch[0] | 转向，回中保持航向 |
| 第五通道拨轮ch[4]正向拨一下回中 | 同步升降 |
| 拨轮反向拨一下回中 | 左右交替升降 |
| 动作中再次拨一下，或推动行驶杆 | 平滑取消动作 |

先经过OFF，再切RL；RUN站稳5秒后拨轮先回中布防，再拨至约70%行程保持0.2秒后回中。持续拨住不重复触发，回中后动作继续执行。方向与预期相反时可加 `--motion-rc-sign -1`。

默认RUN最多30秒。首次地面只做小幅同步动作，观察承载与回差；确认后再测交替和5mm。需要持续运行时可显式加 `--continuous`，原停止保护保留；日志写入logs-length并滚动保存，不提交Git。

## 已知问题

1. **完整移动能力尚未合格。** 部分反向停车、转向、弧线及低速起停指标失败，不能把舞蹈候选作为所有地面工况的完成版本。
2. **机械精度与承载待验证。** 仿真没有充分覆盖实物回差、柔性、干涉、持续负载和温升，5mm以上动作也未开放。
3. **实车漂移不能承诺为零。** 现有观测依赖编码器/IMU积分，没有绝对位置观测，打滑、零偏和轮径误差仍会累积。
4. **历史问题需区分版本。** 初版记录过8Hz极限环、IMU/USB掉线；当前保留停止保护，但新动作版长时间重复性尚无完整实测记录。
5. **训练时间不等于网络进步。** 当前actor与本轮初始化相同，候选需看配对指标；不得把回报或打包完成当作性能改善。

## 安装与复现

当前推荐Ubuntu、Python3.12、项目 `.venv-gpu`。依赖入口为 [requirements.in](requirements.in)、[requirements.gpu.txt](requirements.gpu.txt) 和 [requirements.linux.txt](requirements.linux.txt)。

首次安装GPU环境：

```bash
python3.12 -m venv .venv-gpu
.venv-gpu/bin/python -m pip install --upgrade pip
.venv-gpu/bin/python -m pip install -r requirements.gpu.txt
.venv-gpu/bin/python -m pip install -r requirements.in
```

GPU文件记录PyTorch 2.14.1+cu130配置，需要匹配NVIDIA驱动；Linux版本清单记录MuJoCo 3.17.0、Gymnasium 1.4.0、SB3 2.9.2、ONNX Runtime 1.31.1等，其CPU torch不要覆盖GPU环境。实际加速设备由 `TRAINING_DEVICE`输出确认；GPU更新策略网络，CPU负责MuJoCo与多数评估。

树莓派只需要numpy、onnxruntime、pyserial及部署包，沿用已有 `~/wheelleg/.venv`即可，不安装训练用PyTorch/MuJoCo。

按要求，本次发布已删除独立单元测试、回归夹具、测试向量、旧权重与原始日志；保留现场check_link、validate-only、训练评估、ONNX核验与生产工程依赖。原始训练机绝对路径只作历史记录，当前模型按本目录解析，可迁移后继续训练。

## 标准倒立摆（历史）

项目最初使用InvertedPendulum-v5验证MuJoCo、Gymnasium和PPO的训练/保存/重载链路。该示例只说明环境可用，不代表轮足控制能力；旧train_demo与对应模型/日志已删除，当前直接使用轮足环境和最新模型。

## 官方参考

- [MuJoCo Python](https://mujoco.readthedocs.io/en/stable/python.html)
- [Gymnasium MuJoCo](https://gymnasium.farama.org/environments/mujoco/)
- [Stable-Baselines3 PPO](https://stable-baselines3.readthedocs.io/en/master/modules/ppo.html)
- [自定义环境](https://stable-baselines3.readthedocs.io/en/master/guide/custom_env.html)
- [ONNX Runtime](https://onnxruntime.ai/docs/)

第三方电控驱动、RTOS与DSP保留原授权，见 [下位机第三方说明](下位机/Docs/third-party.md)。
