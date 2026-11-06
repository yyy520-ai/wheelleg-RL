> 2026-11-01更新：默认upper_v2为interface 3完整反馈监视，支持shadow/TEST_ONLY/显式STOP；旧角度请加--profile 2。30 ms/60 ms合同及下位机清单见[时序交接](UPPER_LOWER_TIMING_HANDOFF.md)，运行见[上位机说明](UPPER_V2.md)。以下旧v1协议与历史记录保留。

> 2026-11-01：[v2上位机收包与事件确认程序](UPPER_V2.md) 已有匹配的 MC02 UART10 通信实现，115200 8N1，待真实上板验收。入口 `python -m robot_link.upper_v2 --serial /dev/ttyUSB0 --baud 115200`。旧 `server.py/client.py` 仍为 v1 TEST_ONLY。v2上报输出轴rad，不再次除减速比；协议见 [v2交接](PROTOCOL_V2_HANDOFF.md)。

# 轮足上下位机通信协议 v1 与电脑—树莓派测试

本轮选择：先通过局域网TCP验证，再将相同二进制帧用于UART。电脑模拟下位机MC02，树莓派模拟上位机策略端。现有下位机工程和训练接口均不修改。

所有已实现程序只支持`TEST_ONLY`，记录虚拟力矩，不连接CAN、不发送电机指令。电脑产生的是合成传感器状态，不是机器人动力学仿真。通信通过不能证明机器人能够平衡。

## 一、先运行两机测试

推荐第一轮使用默认probe模式：电脑100Hz上传合成状态，树莓派每次回复轮1 `+0.1N·m`、轮2 `-0.1N·m`。电脑核对数值、帧校验、顺序、有效期，并输出统计。

### 1. Windows准备测试包

```powershell
Set-Location E:\RL
.\.venv\Scripts\python.exe -m robot_link.make_bundle
scp .\outputs\robot-link-test.zip robot@192.168.5.3:~/wheelleg/
ssh robot@192.168.5.3
```

`192.168.5.3`来自之前部署记录，若当前地址不同请替换。本轮读取该地址的SSH连接超时，所以尚未执行两机实测。先确认电脑与树莓派网络互通。

### 2. 在树莓派终端解压并启动

```bash
mkdir -p ~/wheelleg/link-test-v1
~/wheelleg/.venv/bin/python -m zipfile -e ~/wheelleg/robot-link-test.zip ~/wheelleg/link-test-v1
cd ~/wheelleg/link-test-v1
~/wheelleg/.venv/bin/python -m robot_link.server --host 0.0.0.0
```

看到`LISTENING`后保持该终端运行。TCP端口默认8765，只用于受信局域网测试，不含身份认证。默认probe模式仅依赖Python标准库，无需联网安装包。Ctrl+C结束服务。

### 3. 在Windows另一个PowerShell终端发送

```powershell
Set-Location E:\RL
.\.venv\Scripts\python.exe -m robot_link.client --host 192.168.5.3 --seconds 20 --expect-probe --report outputs\robot-link\pc-pi-probe.json
```

正常先显示`HANDSHAKE_OK`，约20秒后显示JSON报告。关注：

- `test_passed: true`：当前测试条件通过。
- `states_sent`、`commands_received`、`commands_accepted`：发送、收到、接受的帧数。
- `measured_state_hz`：电脑实际发送频率，目标约100Hz。
- `response_age_ms.p95/p99/maximum`：从电脑采样并发送状态到电脑接受回复的时间；包含网络、树莓派处理和电脑调度。
- `rejection_reasons`、`lease_expirations`：应为空和0。
- `motor_commands_sent: false`：本程序没有发送电机指令。

通过条件为：至少95%的发送状态获得有效回复、无拒绝/运行期租期过期/探针数值错误，跳过调度周期不超过5%（短测试允许2个）。它是通信开发检查标准，不是实机控制的最终验收标准。

Windows程序使用高精度性能计数器与非阻塞收包，按绝对计划时间发送，不积压补发旧状态；循环最多休眠1ms，避免依赖Windows socket超时等待的粗粒度。运行期间申请1ms定时器分辨率，退出时释放，不修改持久系统配置。电脑与树莓派都不是硬实时系统，不能仅凭请求100Hz认定实际满足周期。

### 4. 注入坏帧与重复帧

树莓派默认服务可接受后续新连接。电脑运行：

```powershell
.\.venv\Scripts\python.exe -m robot_link.client --host 192.168.5.3 --seconds 20 --expect-probe --inject-every 20 --report outputs\robot-link\pc-pi-faults.json
```

每20个状态额外插入杂字节、一帧CRC损坏数据及上一帧的重放。树莓派终端`SESSION`统计应显示CRC错误和拒绝帧，电脑仍应收到正常回复。损坏帧不会变成力矩指令。

## 二、使用已训练ONNX测试

停止树莓派的probe服务，在同一目录启动：

```bash
~/wheelleg/.venv/bin/python -m robot_link.server --host 0.0.0.0 --policy onnx
```

Windows运行（此时不要加`--expect-probe`）：

```powershell
.\.venv\Scripts\python.exe -m robot_link.client --host 192.168.5.3 --seconds 20 --report outputs\robot-link\pc-pi-onnx.json
```

打包程序读取`outputs/wheelleg-ppo/recommended-run.txt`，同时打包该轮的`policy.onnx`、冻结的`policy_spec.json`和共用观测构造模块，避免输入顺序或缩放不一致。ONNX模式需要NumPy与ONNX Runtime；之前树莓派虚拟环境已有对应依赖，是否仍完整需实际运行确认。包内`manifest.json`记录来源与SHA256。

数据路径：合成原始状态 → `build_observation()`构造18维输入 → ONNX → 输出2维动作并换算成N·m → COMMAND → 电脑校验后记录。仍没有真实机器人闭环。

## 三、完整帧格式

名称：WheelLeg Link v1。**所有多字节整数和浮点数均小端；浮点为IEEE754 float32；禁止直接依赖C结构体默认对齐。**

```text
24字节帧头 | N字节载荷 | 2字节整帧CRC16
```

| 帧内偏移 | 字段 | 类型/字节 | 含义 |
| --- | --- | --- | --- |
| 0 | magic | 2 | 固定`57 4C`，ASCII `WL` |
| 2 | version | uint8 / 1 | 当前1，不兼容版本拒绝 |
| 3 | type | uint8 / 1 | 消息类型 |
| 4 | payload_length | uint16 / 2 | 仅载荷长度N，最大256 |
| 6 | session_id | uint32 / 4 | 下位端生成的非零会话号，新连接重新生成 |
| 10 | sequence | uint32 / 4 | 各发送端独立递增，包含握手帧，允许模2³²回绕 |
| 14 | timestamp_us | uint64 / 8 | 发送设备自身单调时钟；STATE填写采样时间 |
| 22 | header_crc16 | uint16 / 2 | 覆盖帧头偏移0—21 |
| 24 | payload | N | 对应消息载荷 |
| 24+N | frame_crc16 | uint16 / 2 | 覆盖完整帧头24字节与载荷，不含自身 |

两处均用CRC-16/CCITT-FALSE：poly=`0x1021`，init=`0xFFFF`，RefIn/RefOut=false，xorout=`0`。结果以小端发送。标准校验：ASCII `123456789` → `0x29B1`，发送字节`B1 29`。CRC用于检测传输错误，不用于身份认证。

解码器先验证帧头CRC再相信长度；处理分包、粘包和噪声，整帧CRC失败后重新寻找帧头。合法但未收完整的候选帧等待100ms后丢弃并重同步。这是流恢复时间，**不是控制指令的有效期**。参考字节向量见`frame_vectors.json`。

### 消息类型

| type | 名称 | 方向 | 载荷/整帧字节 |
| --- | --- | --- | --- |
| 0x01 | HELLO | 电脑/未来MC02 → 树莓派 | 10 / 36 |
| 0x02 | HELLO_ACK | 树莓派 → 下位端 | 10 / 36 |
| 0x10 | STATE | 下位端 → 树莓派 | 84 / 110 |
| 0x20 | COMMAND | 树莓派 → 下位端 | 24 / 50 |

握手成功前不处理正常状态。HELLO和ACK共用载荷：

| 载荷偏移 | 字段 | 类型 | 取值 |
| --- | --- | --- | --- |
| 0 | role | uint8 | 1下位端、2策略端 |
| 1 | mode | uint8 | 1 TEST_ONLY |
| 2 | interface_id | uint16 | 1，对应现有wheelleg_balance_v1观测约定 |
| 4 | state_rate_hz | uint16 | 当前100 |
| 6 | wheel_torque_limit_nm | float32 | 当前2.8 |

角色、模式、接口版本、频率或力矩上限不匹配，握手拒绝。修改关节顺序、单位、零点语义或观测缩放时，应升级接口标识，并同步训练、推理和固件。会话号仅防止旧连接误用，不是安全认证令牌。

### STATE：原始传感器状态

| 载荷偏移 | 字段 | 类型 | 单位与约定 |
| --- | --- | --- | --- |
| 0 | valid_flags | uint32 | bit0 IMU、bit1四关节、bit2两轮均有效；本版必须为7 |
| 4 | fault_flags | uint32 | 0正常，任意非零拒绝策略输出 |
| 8 | quaternion_wxyz | float32[4] | 机身到世界旋转，顺序w,x,y,z |
| 24 | gyro_body_rad_s | float32[3] | 机身坐标角速度，rad/s |
| 36 | hip_position_rad | float32[4] | 与模型关节坐标一致，rad |
| 52 | hip_velocity_rad_s | float32[4] | 对应关节速度，rad/s |
| 68 | wheel_velocity_rad_s | float32[2] | **减速箱输出轴**角速度，rad/s |
| 76 | previous_wheel_torque_nm | float32[2] | 下位端上次接受、限幅后的输出轴力矩命令，N·m；不是测量力矩 |

机身坐标为x前、y左、z上，世界重力向-z；必须先修正IMU安装方向。关节顺序为`1腿大腿_joint、2腿大腿_joint、3大腿_joint、4大腿_joint`；轮顺序为`1腿轮_joint、2腿轮_joint`。**它们与实物左右、正负方向的对应关系必须标定，不能依据名称猜测。**

所有反馈先转换到模型坐标，再发送；角度先完成电机零点标定，树莓派随后按`policy_spec.json`扣除站立参考角。所有float必须有限；四元数范数要求0.8—1.2；前一轮力矩不能超过±2.8N·m。无效数据触发零力矩STOP。

`fault_flags`预留语义：bit0急停、bit1关节驱动故障、bit2轮驱动故障、bit3 IMU异常、bit4链路异常、bit5温度异常、bit6电源异常，其余保留。MC02尚未实现这些检测；当前Python仅检查是否非零，不伪造实际保护完成状态。

### COMMAND：两轮力矩

| 载荷偏移 | 字段 | 类型 | 含义 |
| --- | --- | --- | --- |
| 0 | reference_sequence | uint32 | 这次推理使用的STATE序号 |
| 4 | reference_sample_time_us | uint64 | 原样回填该STATE的采样时间 |
| 12 | valid_for_ms | uint16 | 从该状态采样时间起有效，当前30，允许1—30 |
| 14 | mode | uint8 | 0 STOP、1 TEST_ONLY；其他值拒绝 |
| 15 | reason | uint8 | 0正常、1状态无效、2策略异常；其他值保留 |
| 16 | wheel_torque_nm | float32[2] | 轮1、轮2输出轴力矩，范围±2.8N·m |

输出已经是N·m，不是归一化动作或C620电流码，不能再乘2.8或重复乘减速比。未来MC02负责输出轴力矩到实际电流指令的换算。

当前TEST_ONLY不得被实际固件当成电机使能模式。本版没有ARM/RUN消息；真实电机控制的人工使能、故障锁存和关节处理应另行设计、验证并升级协议，不能把探针程序直接连到执行输出。

## 四、序号、有效期与停止规则

1. 每次建立连接，下位端创建新的非零session_id；回复必须属于同一会话。
2. 序号使用模2³²比较：`0 < (new-old) mod 2^32 < 2^31`才算新帧。相同、倒序帧丢弃；长时间运行应避免跨越半个序号空间不通信。
3. 下位端保存已发送STATE的序号和本地采样时间。COMMAND必须准确引用其中一条，且引用序号比上次接受的新。
4. 下位端使用自己的时钟计算`当前时间 - 被引用STATE采样时间`，必须在0—valid_for_ms内。回复刚收到也不代表新鲜；跨设备的帧头时间戳不能直接相减。
5. 接受后仍只允许输出到`采样时间 + valid_for_ms`，不从收包时间重新延长。到期没有新指令，虚拟力矩归零并锁存故障；后续指令拒绝，重新开始测试才建立新接收状态。
6. STOP必须携带两个零力矩；有效会话和新序号的STOP立即归零并锁存，不要求旧STATE仍在有效期内。断开连接或测试退出同样清零虚拟力矩。
7. 树莓派批量收到多条状态时只计算最新的一条，不积压旧推理任务；它500ms没有新状态便结束会话，握手等待上限5秒。这些服务清理时限不能替代下位机30ms的独立保护。

100Hz的STATE/COMMAND本身承担链路活性检测，因此本版不再单独增加心跳帧。30ms是当前通信验证参数，不是已经经过实机论证的安全阈值；出现超时应先查看调度、网络与推理延迟，不能为使报告通过而随意放宽。

## 五、UART与带宽

同样的帧可用于UART。建议921600、8N1、无流控、全双工；未来MC02优先采用DMA接收与空闲中断，并把中断收到的字节交给流解析器，不能认定一次中断就是完整一帧。收发缓冲区及DMA生命周期要独立管理。

100Hz时，状态方向为110×100=11,000B/s，8N1约110kbit/s；回复方向为50×100=5,000B/s，约50kbit/s。两方向独立计算；921600分别约12%和5.4%，115200的上行已约95%，余量不足。

若已有USB转3.3V TTL设备，可选用相同程序测试串口：

```powershell
# Windows，COM7替换成实际端口
.\.venv\Scripts\python.exe -m robot_link.client --serial COM7 --baud 921600 --seconds 20 --expect-probe
```

```bash
# 树莓派，设备名必须通过实际接线和系统枚举确认，不能直接照搬
~/wheelleg/.venv/bin/python -m robot_link.server --serial /dev/实际串口设备 --baud 921600
```

硬件须为3.3V TTL兼容，TX/RX交叉并共地，不能直接使用RS-232或5V信号。Windows与树莓派各自需要对应串口链路；两块板的普通USB口直接相连不会自动产生这个串口。串口模式服务一次会话后退出，需要重新启动测试。

## 六、本机验证与文件

本机可以先不接树莓派：

```powershell
Set-Location E:\RL
.\.venv\Scripts\python.exe -m unittest robot_link.test_protocol -v
.\.venv\Scripts\python.exe -m robot_link.self_test --with-onnx E:\RL\outputs\wheelleg-ppo\20261019-225648
```

自检会临时启动本机TCP服务，依次检查probe、噪声/坏CRC/重复帧、50ms迟到回复的拒绝、实际ONNX推理。50ms延迟场景中`test_passed=false`是预期，外层`scenario_passed=true`表示确实拒绝了过期指令；不要把它误认为普通链路测试成功。

已完成17项协议检查和以上4个本机TCP场景。3秒ONNX场景发送/接受均300帧，100Hz；响应时间随机器负载和调度变化，以最新JSON报告为准。这是同一台Windows电脑上的结果，不能代表电脑—树莓派网络、UART或真实机器人周期。

| 文件 | 用途 |
| --- | --- |
| `protocol.py` | 帧、CRC、状态/力矩编解码、接收指令检查 |
| `transport.py` | TCP与可选UART字节流适配 |
| `server.py` | 树莓派策略端，默认probe，可选zero/onnx |
| `client.py` | 电脑模拟下位机、100Hz发送、延迟与拒绝统计 |
| `test_protocol.py` | 协议与有效期单元检查 |
| `self_test.py` | 本机多进程TCP验证与故障注入 |
| `make_bundle.py` | 打包独立测试程序与冻结策略 |
| `frame_vectors.json` | 便于C固件交叉核对的完整十六进制参考帧 |

本机记录在`E:\RL\outputs\robot-link\local-checks`。测试代码没有修改或调用现有下位机固件；MC02协议移植、真实UART和两机网络验收均待完成。
