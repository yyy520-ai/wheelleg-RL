# 传感器数据怎样送给策略

2026-11-02：当前契约为 `wheelleg_balance_motor_directions_v3`。仿真和实机的原始 `gyro_body_rad_s` 均为 base_link 的 X前/Y左/Z上机体系。为沿用既有权重，`build_observation` 按 spec 的 `gyro_preprocessing.body_to_policy` 完整旋转到历史训练惯性坐标，再执行缩放和裁剪；不要在下位机或串口解析处重复变换。ONNX metadata 必须携带同一 `gyro_transform_sha256`，正式 RUN 禁用旧 v2 输入。默认模型包在 `outputs/wheelleg-ppo/20261102-body-gyro-v3/deployment`，未重训；电机方向、协议和原始遥测不变。旧版 env 仅在离线评估时明确重现其历史惯性角速度语义。

2026-11-01：新观测版本为wheelleg_balance_motor_directions_v2；四个DM顺时针为正、两个M3508逆时针为正（均从输出轴看）。状态须带joint_coordinate_convention="dm_cw_m3508_ccw_v2"。已有策略已等价转换到outputs/wheelleg-ppo/20261101-motor-directions-v2；详见[MOTOR_DIRECTIONS.md](../MOTOR_DIRECTIONS.md)。

本目录包含仿真和部署共用的观测接口，以及独立的零输出演示。真实轮足策略位于 outputs/wheelleg-ppo 的各训练目录；MC02固件尚未接入。此目录不发送电机指令、不执行C620电流换算。

## 2026-11-01 竖直定位标定接口

`encoder_calibration.py` 接收已展开回绕的电机轴角度，将其换算为模型输出轴关节角度：

```python
q_model = motor_to_model_position(
    motor_rad, reference_motor_rad, signs, reductions,
    spec['encoder_calibration']['q_ref_rad'],
)
state['hip_position_rad'] = q_model.tolist()
state['joint_coordinate_convention'] = "dm_cw_m3508_ccw_v2"
obs = build_observation(state, spec)
```

`q_ref=[-1.401378575435,0.923092709642,-0.923092709642,1.401378575435] rad` 对应机身水平、四大腿竖直的定位姿态；它不是PD站立目标。站立目标与策略中的 `hip_zero_rad` 继续为 `[0,0,0,0]`。仿真直接提供这个模型坐标下的角度；实物通过上述换算进入同一坐标，因此不在观测构造时再减一次 q_ref。

新模型四个关节方向sign均为+1；上电后定位读数仍须采样，配置中暂为null。以上函数仅用于原始电机轴反馈；v2包已经是输出轴角度，直接q_ref加包内角度，不能再除减速比。19.20321是截图中的参考减速比，须逐台核对。转速若已确认是电机轴单位，才使用 `motor_to_model_velocity`；位置单位不能证明速度单位。电机重启后标定失效，失效检测和使能门控仍须由下位机实现。当前模块不包含回绕展开、重启检测和硬件通信。

训练前用1024组样本、全部16种方向组合和随机编码器起点，验证新标定换算恢复的18维观测与仿真直接输入一致。此项验证不包含真实零点误差或传感器噪声。

## 核心过程

MC02采集IMU和电机 → 根据安装方向、零点、正负号转换状态 → 树莓派解析一帧状态 → 构造观测数组 → 模型推理 → 动作缩放为两轮输出轴力矩 → 后续由MC02接收、限幅、换算驱动器指令。

模型不会主动读取IMU。树莓派程序需要在每个策略周期主动把最新观测传入模型。暂按100Hz，即每10ms运行一次策略，底层关节PD在MC02以更高频率执行。实际频率需要与训练一致，并通过完整通信周期测试。

## 先在Windows运行

```powershell
Set-Location E:\RL
.\.venv\Scripts\python.exe .\robot_interface\demo_sensor_to_policy.py
```

脚本读取`sample_state.json`，调用同目录`interface-demo.onnx`，打印观测与力矩请求。示例状态表示绕机身Y轴转动+10°，角速度0.1rad/s。示例模型固定输出零，**只能证明数据接口能运行，不能控制平衡**。

如需重建演示模型：

```powershell
.\.venv\Scripts\python.exe .\robot_interface\build_demo_model.py
```

接口检查：

```powershell
.\.venv\Scripts\python.exe .\robot_interface\test_observation.py
```

检查内容包括四元数方向、纯偏航不改变重力观测、q和-q等价、关节与轮速缩放、非法IMU/故障/NaN数据拒绝、动作限幅、模型版本匹配，以及MuJoCo状态与同一观测函数的兼容性。

## 18维观测约定

`policy_spec.json`是训练和部署共享的约定。**必须从训练开始就使用它；训练结束后不能随意改变字段、顺序、单位和缩放。**

| Python下标 | 内容 | 原始单位 | 固定缩放 |
| --- | --- | --- | --- |
| 0:3 | 机身坐标系下的重力方向 | 无量纲单位向量 | 1 |
| 3:6 | IMU机身角速度wx、wy、wz | rad/s | 0.25 |
| 6:10 | 四个主动关节相对站立零点的角度 | rad | 1 |
| 10:14 | 四个主动关节角速度 | rad/s | 0.05 |
| 14:16 | 两个轮子减速箱输出轴角速度 | rad/s | 0.05 |
| 16:18 | 上个策略周期MC02接受的两轮力矩指令 | N·m，先除以2.8归一化 | 1 |

最终形状为`float32 [1,18]`，第一维1表示一次处理一帧。所有元素缩放后限制在[-10,10]，NaN和无穷值先拒绝，不用clip掩盖数值异常。

当前只有固定缩放，没有VecNormalize。如果以后训练引入均值/方差归一化、观测历史或更换网络结构，必须导出相同处理并更新版本，不能只拷贝ONNX。

关节顺序是：1腿大腿、2腿大腿、3大腿、4大腿。轮子顺序是1腿轮、2腿轮。这些名称来自MJCF，不必然等于电机总线ID顺序。

## 姿态、坐标系与单位

- 机身坐标系：X向前、Y向左、Z向上。板载IMU安装方向必须先转换到机身坐标系。
- 四元数顺序固定为`[w,x,y,z]`，表示机身到世界的旋转；不是有些库使用的`[x,y,z,w]`，也不是相反方向的旋转。
- 模型输入使用`R.T @ [0,0,-1]`得到的机身重力方向。直立时为`[0,0,-1]`；+10°绕Y转动的例子约为`[0.17365,0,-0.98481]`。
- 角速度也要在机身坐标系中表达。角度用弧度，角速度用rad/s。`角度×π/180=弧度`，`输出轴rpm×2π/60=输出轴rad/s`。
- 编码器角度与速度必须转换到模型关节的正方向和零点。两个电机编号或安装方向不同，指令正负号可能不同，不可默认两轮数字同号就是同时向前滚动。
- C620反馈若是电机转子转速，需要按实际减速比换算到减速箱输出轴；输出端2.8N·m不再乘减速比。需先核对具体驱动器反馈定义。
- 不直接把运动中的加速度计原始读数当重力；姿态四元数来自MC02上的姿态估计。这里未实现IMU标定与姿态滤波。

## MC02需要提供什么

`sample_state.json`给出状态字段示例。它是建议的数据内容，**不是MC02现有固件协议**：

```json
{
  "schema": "mc02_state_v1",
  "sequence": 42,
  "sample_time_us": 420000,
  "imu_valid": true,
  "fault_flags": 0,
  "quaternion_wxyz": [1, 0, 0, 0],
  "gyro_body_rad_s": [0, 0, 0],
  "hip_position_rad": [0, 0, 0, 0],
  "hip_velocity_rad_s": [0, 0, 0, 0],
  "wheel_velocity_rad_s": [0, 0],
  "previous_wheel_torque_nm": [0, 0]
}
```

`previous_wheel_torque_nm`表示上一个策略周期被下位机实际接受、经过本地限幅的指令，已经转换回模型关节符号；它不是电流或电机输出力矩实测值。仿真中应提供同样含义的上周期指令。复位后填零。

正式通信应增加帧头、长度、版本、序号、采样时间、CRC，使用一致的状态快照。各传感器并非同时采样，固件应记录数据年龄，不能把新IMU与过期电机反馈拼成“新状态”。

可先用每行一个JSON做低速调试，再换成二进制帧。100Hz时JSON帧可能超过115200波特率可用带宽，要按帧长和发送频率核算，避免旧状态在串口缓冲区排队。示例`--stdin`只接收终端输入的JSON行，未实现UART读取、时钟同步、序号检查、状态年龄限制或看门狗。

## 推理的核心代码

```python
spec = load_spec("policy_spec.json")
policy = PolicyRuntime("真实策略.onnx", spec)

# state由接收和解码模块提供，数据已经完成零点、方向、单位转换。
obs = build_observation(state, spec)    # float32 [1,18]
action, torque_nm = policy.infer(obs)  # [1,2]动作，以及两个输出轴力矩
```

策略输出约定为[-1,1]，再乘2.8转换成两轮N·m，例如`[0.2,-0.1]`对应`[0.56,-0.28] N·m`。这两个数字的正方向仍是模型轮关节轴方向。MC02需要转换到电机协议的符号与电流，不能直接把N·m当作C620报文整数发送。

将来部署循环中，每次接收新状态、检查版本/时效/故障、构造观测、推理、输出动作。过期或非法状态不能继续用旧指令无限运行，下位机应独立实施已验证的超时与保护状态。此目录的离线演示只打印结果，不包含实际收发与保护状态机。

## 仿真与实物共用

`observation.py`提供`state_from_mujoco()`，将仿真中的姿态、机身角速度与编码器状态转换成相同状态结构，再调用同一个`build_observation()`。未来Gymnasium环境与树莓派部署均应复用这一个函数。

模拟器中的位置、真值地速、接触力等可以用于奖励或调试，但本18维接口不把实物尚未可靠获取的量作为策略输入。

## 当前不能直接使用的模型

- 先前训练的倒立摆策略：状态维数、动作定义和机器人结构都不同。
- 树莓派25→64→64→6合成网络：只是运行环境测试，既不符合本接口，也没有学过平衡。
- 本目录18→2的零输出网络：只是数据链路演示。

要获得真正的轮足策略，下一步仍需建立使用本观测约定的Gymnasium环境、训练PPO、导出确定性动作网络，再对比训练框架与ONNX的数值输出和完整仿真效果。

在树莓派上离线演示只需要现有NumPy和ONNX Runtime。复制整个`robot_interface`目录后运行其中的`demo_sensor_to_policy.py`即可；不需要在树莓派安装MuJoCo或PyTorch。生成演示模型的脚本与MuJoCo适配检查仅在Windows开发端使用。本次尚未复制到树莓派或通过SSH验证。
