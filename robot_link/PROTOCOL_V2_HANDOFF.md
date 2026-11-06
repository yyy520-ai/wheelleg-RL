# WheelLeg Link v2：下位机反馈与指令交接

**2026-11-02最新：用户要求纯通信测试，当前下位机默认MC02_COMM_TEST_ONLY=1，腿/轮全部禁输出、设零档不写FE。新增ACK `(2,1,6,100,2.8)` 选择profile6，UART10仍460800，FULL_STATE100 Hz不变；COMMAND交独立测试模块，逐条回COMMAND_REPORT 0x21（72字节载荷）。不需RC、设零或有效传感器。RUN原因16拒绝，TEST只测时效，STOP只清测试计时。**

**[正式回报布局/计数/时间语义](../下位机/RM_Ground_Template/Docs/comm-test-wire.md)、[Pi独立测试脚本与操作](../下位机/RM_Ground_Template/Docs/mcu-pi-test.md)是本次交接依据。现有upper_v2尚不支持profile6，请用提供的comm_test_client.py或按文档接入。下文profile2/3/5控制逻辑保留，但当前产物禁止执行；恢复控制须明确重新编译控制版本。**

2026-11-02当前配置：下位机UART10已改为 **460800 8N1**，新增 **interface 5：100 Hz完整反馈、源状态起算1～30 ms期限**，并完成两轮周期RUN执行。interface 2/3保留原报文语义和反馈频率，但也使用当前物理波特率460800；interface 4/60 ms备选未实施，握手会拒绝。

上位机已支持profile 5监视、影子推理、TEST_ONLY和显式STOP，production程序仍无RUN入口。其默认仍为115200/profile 3，连接新固件必须显式加 `--baud 460800 --profile 5`。物理口为PE3 TX / PE2 RX。实测步骤见[MCU与Pi联调表](../下位机/RM_Ground_Template/Docs/mcu-pi-test.md)，历史链路测量见[时序交接](UPPER_LOWER_TIMING_HANDOFF.md)。本轮未烧录、未实物测试。

模型约定为 `dm_cw_m3508_ccw_v2`：从输出轴看向电机，DM3519正角度/正力矩顺时针，M3508正电流/正rpm逆时针（用户已分别确认）。四关节、两轮sign均已写为+1，四关节q_ref已同步新模型。DM转子角度展开后除19.20321；MIT T_ff已经是输出轴Nm，不再乘除减速比。只配合新模型及新策略使用，见[电机方向约定](../MOTOR_DIRECTIONS.md)。

**执行边界：** 本地四关节PD按遥控RL档启动，不依赖上位机。两轮仅在profile 5收到有效COMMAND.RUN后，且本地遥控/反馈/代次、关节PD RUNNING及target_reached均满足时，获得输出权并每5 ms提交两轮CAN力矩。target_reached仅表示PD目标斜坡已到模型0，不能据此声称实际腿姿已经收敛。TEST_ONLY永不驱动轮；profile 3即使接收RUN也不执行轮力矩。COMMAND.STOP由底盘任务退出RL，之后须双下再入档。CONTROL_STATUS.output_enabled表示任一执行器启用，轮输出单独看FULL_STATE bit3。

IMU已为机体X前/Y左/Z上、四元数body→world，上传后不得再次转轴。轮力矩系数为 `Nm=current_code*0.00030029296875`，限制±2.8 Nm，右CAN2第1槽/左CAN1第2槽。上一轮力矩指最后成功入CAN队列的量化命令，既不是新收到的COMMAND，也不是电机测量力矩。

详表：[FULL_STATE布局及参考帧](../下位机/RM_Ground_Template/Docs/full-state-wire.md)、[COMMAND邮箱](../下位机/RM_Ground_Template/Docs/command-mailbox.md)、[UART10接线与调度](../下位机/RM_Ground_Template/Docs/uart10-link.md)。本轮未烧录、未实际驱动电机。

## 1. 实现边界与入口

下位机工程：`E:\RL\下位机\RM_Ground_Template`。

已实现：

- 四个 DM3519 的位置展开、19.20321 减速比换算、硬件设零流程中的软件累计值清零、参考有效性管理。
- `MC02_Link_BuildFrame()`：生成下面定义的 JOINT_STATE / CONTROL_STATUS 完整二进制帧。
- `MC02_Link_AckEvent()`：通信接收层完成报文校验之后，确认当前事件，**不使能电机**。
- DT7 模式改变、进入/退出 RL、设零过程与角度有效性改变的事件记录。

串口、握手、事件、完整上传与COMMAND接收由 `mc02_uart_link.c` / `mc02_link_engine.c` 调度；打包器为 `mc02_full_state.c`，邮箱为 `mc02_command.c`，两轮执行为 `mc02_wheel_control.cpp`。尚需真实MCU→Pi的100 Hz/引用年龄/到期统计实测，以及上位机后续RUN入口；当前 `upper_v2.py`仅监视、影子推理和TEST_ONLY/STOP。旧 `protocol.py` / `server.py` 为v1，不能接收v2。

下位机入口头文件：`App/Inc/mc02_lower_link.h`、`App/Inc/mc02_joint_state.h`、`App/Inc/mc02_remote.h`。

```c
uint16_t MC02_Link_BuildFrame(uint8_t type,
    uint32_t session, uint32_t sequence, uint64_t timestamp_us,
    uint32_t now_ms, uint8_t *out, uint16_t capacity);
int MC02_Link_AckEvent(uint32_t event_id);
```

返回帧长，参数/类型/容量错误时返回 0。调用者负责非零新会话号、递增序号、64 位单调微秒时钟及 TX 缓冲区生命周期。`now_ms` 必须来自 HAL_GetTick，与电机接收任务时钟相同；`timestamp_us` 为构建快照的时刻。这里不承诺四个关节同时采样，以各自 `sample_age_ms` 为准。任务上下文调用；完整链路任务应留足栈空间，例如 2 KB 以上并实测高水位。

## 2. 角度定义：上位机不要再次除减速比

用户已确认：

| 参数 | 定义 |
|---|---|
| 电机位置反馈 | 电机轴角度，rad |
| 电机 CAN 编码范围 | −12.5～+12.5 rad；POS_MAX 保持 12.5，不改编码比例 |
| 实际回绕 | +12.5 附近跳到 −12.5，反向相反；周期 **25 rad** |
| 减速比 | **19.20321** |
| 正方向 | 从输出轴端看向电机，**顺时针为正** |
| 上报角度 | 已展开、已除减速比的连续**输出轴 rad** |

下位机每个关节分别处理：

```text
delta = raw_now - raw_previous
delta > +12.5 → delta -= 25
delta < −12.5 → delta += 25
motor_continuous_rad += delta
output_position_rad = motor_continuous_rad / 19.20321
```

普通经过 0 不额外处理；例如 `12.49 → −12.49` 是正向约 0.02 电机轴 rad，输出轴增加约 0.00104149 rad。软件回绕计数不是输出轴整圈计数：一次编码回绕为 25 电机轴 rad，而不是 2π。

JOINT_STATE上报值以最近一次硬件设零姿态为物理零点，**它不是模型q**。下文转换仅适用于JOINT_STATE；新FULL_STATE的 `hip_position_rad` 已由下位机完成q_ref/sign转换，不能重复加q_ref。

上位机须先转换：

```text
q_model[i] = q_ref[i] + model_sign[i] * output_position_rad[i]
obs_hip[i] = q_model[i] - policy_spec.hip_zero_rad[i]
```

若硬件设零时四个大腿处于此前约定的竖直参考姿态，则：

```text
q_ref_rad = [-1.401378575435, 0.923092709642,
            -0.923092709642, 1.401378575435]
```

新工作模型`model_sign[4]=[+1,+1,+1,+1]`；原历史模型对应符号为四个-1，且q_ref也与上表反号。M3508轮子保持逆时针为正。不得再次把本包输出轴rad输入“电机轴角度/减速比”的旧转换入口。若使用其他设零姿态，必须同步更换q_ref。上位机不得在收到ZERO_BEGIN时自行把q_ref设成0。

顺序固定：右后、右前、左前、左后；对应 Slave ID 01、02、03、04，反馈 Master ID 11、12、13、14（十六进制）。右两关节 CAN2，左两关节 CAN1。两轮同样右 CAN2/0x201、左 CAN1/0x202，但本 JOINT_STATE 仅含四个 DM 关节。轮电机减速比不是这里的 19.20321；本轮没有新增轮速换算，也没有推断 DM 速度反馈单位。

## 3. 展开有效性和设零清零

初次收到反馈可以显示诊断角度，但 `reference_mask=0`，不能用于控制。每个关节反馈间隔超过 50 ms，角度范围异常/非有限数，或差值恰好为无法确定方向的半周期时，失效并锁存；新帧到来不会偷偷恢复参考，需重新设零。连续展开要求相邻有效采样间真实转动小于 12.5 电机轴 rad。50 ms 是当前固件阈值，必须用实机反馈频率验证；它不等于未来控制指令的 30 ms 有效期。

重设零点流程：

1. DT7 双下稳定 50 ms 后，左中右下稳定 50 ms，触发一次 ZERO_BEGIN。
2. `zero_epoch` 加 1；四个关节的累计角、回绕计数、上一帧基准全部清零，清除参考/连续性有效标志。进入设零状态就清零，不等待 FE 发完才处理。
3. 原流程先给四个 DM 发 `FF FF FF FF FF FF FF FD`，并发送两轮零电流；全部 CAN 发送确认后等待至少 20 ms。
4. 四个 DM 依次发 `FF FF FF FF FF FF FF FE`。每个电机 FE 发送成功后，软件单独进入等待新零点反馈状态；此前的反馈不能重新建立参考。
5. FE 发出后的前 20 ms 不用于建立参考。随后需收到 3 帧 `abs(raw_motor_rad) <= 0.05` 的反馈，且三个解码毫秒时刻不同，才重新建立该关节参考。第一帧种子保留微小真实角度，不强行减掉一个新的软件偏置。
6. 四个 `reference_mask` 位全为 1 时才发 ZERO_REFERENCED 事件。FE 发出后 1000 ms 未建立参考则失效；CAN 发送失败或中途取消设零会使四个软件参考失效。

`zero_state=4` / `zero_sent_mask=15` 只表示 FE 报文发送完成；不等于参考已建立。`reference_mask=15` 表示新近零反馈条件满足，仍不是驱动器专用“设零成功应答”。CAN ACK 不能确认某一个电机确实执行了指令；上板仍需核对姿态与反馈。中途失败可能仅部分电机已改零点，下一次必须重新摆好四个关节后整组设零。

没有电机启动计数/专用重启通知时，软件不能识别所有电机重启：若归零跳变恰好像正常小幅运动，单凭位置无法辨别。已知电机断电重启后必须重新设零；进入/退出 RL **不清除角度累计值**，只有新的设零周期清零。

## 4. 公共帧头

仍为：24 字节头 + N 字节载荷 + 2 字节 CRC。全部整数、IEEE754 float32 均小端，不依赖 C 结构体对齐。

| 帧偏移 | 字段 | 类型 |
|---:|---|---|
| 0 | magic=`57 4C` (`WL`) | 2 字节 |
| 2 | version=**2** | uint8 |
| 3 | type | uint8 |
| 4 | payload_length=N | uint16 |
| 6 | session_id，非零；重连/重启换新值 | uint32 |
| 10 | sequence，本发送方递增 | uint32 |
| 14 | timestamp_us，本设备单调时钟 | uint64 |
| 22 | header_crc16，覆盖偏移 0～21 | uint16 |
| 24 | payload | N 字节 |
| 24+N | frame_crc16，覆盖头部 24 字节及载荷 | uint16 |

CRC-16/CCITT-FALSE：poly 0x1021，init 0xFFFF，非反射，xorout 0。`123456789` 的结果为 0x29B1，线上为 `B1 29`。

握手仍为10字节载荷 `<BBHHf>`（角色、兼容模式字段、接口、反馈Hz、力矩上限）。MCU HELLO固定为 `(1,1,2,100,2.8)`，宣告兼容基线；上位机有且仅有三种合法响应：

- HELLO_ACK `(2,1,2,100,2.8)`：interface 2，保持旧角度监视，拒绝所有COMMAND。
- HELLO_ACK `(2,1,3,50,2.8)`：显式选择interface 3扩展，收到FULL_STATE并可提交COMMAND邮箱请求。旧固件不支持此选择时会拒绝，不能静默回退后发送控制。
- HELLO_ACK `(2,1,5,100,2.8)`：选择interface 5，FULL_STATE目标100 Hz，保留源状态期限1～30 ms；有效RUN可进入两轮执行门控。

HELLO/ACK中的模式字段1保留用于兼容握手，**不赋予执行权限，也不保证所有执行器无输出**。实际轮授权必须来自profile 5的COMMAND.mode=RUN（2）及全部本地门控；ACK和TEST_ONLY不会授权。interface 3不开放轮输出，interface 4未实施。其他参数组合拒绝，limit为float32 2.8。profile在会话内固定；切换须重连。帧头版本始终2，与interface字段不同。

## 5. JOINT_STATE，type=0x11，下位机→上位机

载荷 **48 字节**，整帧 **74 字节**。

| 载荷偏移 | 字段 | 类型 | 说明 |
|---:|---|---|---|
| 0 | zero_epoch | uint32 | 本次零点代次，0 表示尚未发起设零 |
| 4 | tracking_mask | uint8 | bit0～3：各关节连续角度有效 |
| 5 | reference_mask | uint8 | bit0～3：各关节已经建立本次零点参考 |
| 6 | fault_mask | uint8 | bit0～3：各关节角度处理故障 |
| 7 | reserved | uint8 | 0 |
| 8 | output_position_rad | float32[4] | 已展开、除减速比，输出轴顺时针为正 |
| 24 | sample_age_ms | uint32[4] | 距各关节最后有效解码时刻的毫秒数，未建种子为 0xFFFFFFFF |
| 40 | angle_fault | uint8[4] | 下表错误码 |
| 44 | zero_wait_mask | uint8 | bit0～3：等待该关节 FE 或新近零反馈 |
| 45 | reserved | uint8[3] | 全 0 |

若反馈任务在调用者读取 `now_ms` 后更新了样本，快照中的样本时刻可能略晚于调用者时刻，此时 `sample_age_ms` 按 0 编码，不误判超时。时间比较按有符号模差处理，调用者必须使用当前时钟，周期检查间隔须小于 2³¹ ms（约 24.9 天）；正常任务周期远小于此值。

角度错误码：0 正常、1 尚未设零、2 反馈过期、3 半周期方向不确定、4 原始数值非法、5 等待设零、6 新零点反馈等待超时、7 设零失败/取消。

控制使用必须同时要求 `tracking_mask=15`、`reference_mask=15`、`fault_mask=0`、`zero_wait_mask=0`，并检查数据年龄、会话、序号和 zero_epoch。无效时数值可能是保留的旧值或清零值；不能只检查“数字看起来正常”。上位机还必须计入传输和自身等待时间，不能把包内 age 当收到时的全部年龄。

## 6. CONTROL_STATUS，type=0x12，下位机→上位机

载荷 **32 字节**，整帧 **58 字节**。

| 载荷偏移 | 字段 | 类型 | 说明 |
|---:|---|---|---|
| 0 | mode_epoch | uint32 | 每次实际模式改变递增 |
| 4 | zero_epoch | uint32 | 每次开始整组设零递增 |
| 8 | event_id | uint32 | 每次产生新事件递增，0 不使用 |
| 12 | pending_events | uint32 | 未确认事件位集合，见下表 |
| 16 | mode | uint8 | 0 无力、1 设零、2 RL 档请求 |
| 17 | rc_online | uint8 | 遥控是否在线 |
| 18 | rl_requested | uint8 | 是否请求 RL 阶段 |
| 19 | output_enabled | uint8 | 任一执行器输出启用；本地关节PD运行时为1 |
| 20 | zero_state | uint8 | 0 未开始、1 失能中、2 等待、3 发 FE、4 FE 已发送、5 失败、6 中止 |
| 21 | disable_sent_mask | uint8 | 四个 DM 的 FD 已发送位 |
| 22 | zero_sent_mask | uint8 | 四个 DM 的 FE 已发送位 |
| 23 | reference_mask | uint8 | 当前四关节参考有效位 |
| 24 | tracking_mask | uint8 | 当前连续角度有效位 |
| 25 | fault_mask | uint8 | 当前角度故障位 |
| 26 | zero_wait_mask | uint8 | 当前等待参考位 |
| 27 | last_reason | uint8 | 最后一个事件的原因，不代表全部历史事件 |
| 28 | tx_errors | uint32 | 累计 CAN 发送错误，含周期性无力报文 |

事件位：

| bit | 名称 | 上位机处理 |
|---:|---|---|
| 0 | BOOT | 清除旧会话关联的策略/命令缓存 |
| 1 | RL_ENTER | 清空旧待发动作，按当前代次重新检查输入；不是电机已经使能 |
| 2 | RL_EXIT | 立即停止发送非零控制请求，丢弃旧推理结果 |
| 3 | ZERO_BEGIN | 清除旧关节状态、动作历史和待发指令，等待新的 zero_epoch 有效数据 |
| 4 | ZERO_SENT | 仅 FE 发完，继续等待 reference_mask |
| 5 | ZERO_FAILED | 不允许使用该标定周期的状态继续控制 |
| 6 | ZERO_ABORTED | 同上，提示重新整组设零 |
| 7 | RC_LOST | 停止控制请求，等待重新进入模式 |
| 8 | RC_INVALID | 停止控制请求，等待遥控恢复 |
| 9 | ANGLE_STATUS | 重新检查各有效位和错误码；也用于每秒一次的状态确认心跳 |
| 10 | ZERO_REFERENCED | 四个新零点参考已建立，重新构造模型状态 |
| 11 | MODE_CHANGED | 以当前 mode 和 mode_epoch 为准 |

原因码：0 启动、1 拨杆切换/设零进度、2 遥控超时、3 遥控数据非法、4 未定义拨杆组合、5 CAN 错误、6 角度有效性改变、7 上位机STOP。

事件按位合并，不是完整历史队列。若同一包同时带 RL_ENTER 和 RL_EXIT，不能按位顺序依次启动/停止；**以当前 mode、online、各代次和有效位为最终状态**，清理跨代次缓存后再决定是否推理。`event_id`、mode_epoch、zero_epoch 都为设备 RAM 状态，重启清零/重建，会话号必须换新值；比较 uint32 序号按模 2³² 的新旧规则。

## 7. EVENT_ACK，type=0x13，上位机→下位机

载荷 **4 字节**、整帧 **30 字节**，载荷偏移 0 为 uint32 `event_id`。

上位机处理当前状态后回 ACK。下位机通信层须先验证版本、CRC、会话、消息类型、长度和序号，再调用 `MC02_Link_AckEvent(event_id)`。只有 event_id 与当前一致才清除 pending_events；旧 ACK 不能抹掉之后的新事件。ACK 只确认通知，不切模式、不设零、不使能。

interface 2保持JOINT_STATE目标100 Hz、CONTROL_STATUS待ACK时20 ms重发/否则100 ms。interface 3的FULL_STATE为50 Hz，interface 5为100 Hz；两个完整反馈profile的CONTROL_STATUS均为100 ms。新事件/代次变化优先状态，握手后先状态再观测。每秒无pending时请求ANGLE_STATUS ACK；串口忙跳过漏掉的周期，不积队列。超过2500 ms无合法ACK或被接受COMMAND则换session重握手，未连接时HELLO每500 ms。事件密集可能降低实际观测频率。

## 8. COMMAND，type=0x20，上位机→下位机

上位机应保存 `(session_id, mode_epoch, zero_epoch)` 三元组。任何变化都清除旧指令、旧推理结果和上一轮动作缓存；确认新的状态后重建观测。退出 RL、掉线、设零中或参考无效时不得继续复用上一条力矩。

已实现载荷32字节、整帧58字节，全部小端：

| 载荷偏移 | 类型 | 字段 |
|---:|---|---|
| 0 | uint32 | reference_sequence，引用FULL_STATE的帧头sequence |
| 4 | uint64 | reference_sample_time_us，原样回填该FULL_STATE帧头timestamp_us |
| 12 | uint16 | valid_for_ms，1～30 |
| 14 | uint8 | mode：STOP=0、TEST_ONLY=1、RUN=2 |
| 15 | uint8 | reason，上位机诊断原因，原样保留，不当作权限 |
| 16 | float32[2] | 两轮模型输出轴Nm，右、左，每项有限且在±2.8内 |
| 24 | uint32 | mode_epoch |
| 28 | uint32 | zero_epoch |

接收要求：interface 3或5、CRC/精确长度/当前session正确、上位机发送序号递增（与EVENT_ACK共享序号流）。RUN及TEST_ONLY须引用最近8个已成功提交UART发送的FULL_STATE之一，sequence、sample时间及两个epoch精确匹配，且被引用观测有效；当前遥控在线且RL、当前完整反馈及各来源年龄仍有效。TEST_ONLY永不授权轮输出。TTL从**被引用反馈快照**起算，`now_us < reference_sample_time_us + valid_for_ms*1000`，接收不重置时限；不比较Pi与MCU两个时钟。

同一session/epochs内，新的被接受引用还必须具有更新的帧头sequence（uint32模差为正）和严格递增的sample时间。同一或较旧引用拒绝，原因15 `REFERENCE_ORDER`；不能通过增加COMMAND序号或TTL续租旧观测。普通UART错误、命令失效不清该排序；新session或实际模式/零点代次变化才重建。

STOP要求两轮力矩均为有限零值；保留当前session和递增sequence校验，忽略引用、TTL和两个epoch，以允许旧观测已经过期时仍能停车。通信任务清邮箱并置STOP请求，底盘任务消费后退出RL/停止本地PD、保持轮零电流；待消费STOP不会因UART错误/重连丢失。STOP尚未消费时拒绝新RUN。收到STOP后用CONTROL_STATUS的OFF及RL_EXIT确认，不能将仅已发送STOP当作电机执行确认。

无效COMMAND、TTL到期、遥控退出/失联、代次改变、当前反馈失效、串口解析错误或新session清旧命令；已运行的轮控制在下一次底盘Poll取消待发轮请求并提交两轮零电流。坏CRC不能被当作STOP内容执行。每个已提交的轮CAN批次保留自身expires，邮箱新RUN不能延长旧待发批次。普通命令到期/链路失效仅停止轮输出，独立腿PD仍按其遥控/反馈条件运行；合法STOP退出整组RL。轮CAN失败或严重调度失败也退OFF，须双下重新入档。

邮箱接受不等于CAN执行；`previous_wheel_torque_nm`仅在实际成功加入CAN队列后更新。`MC02_Command`提供接受/拒绝/到期计数，以及 `last_reference_age_us`、`last_accepted_age_us`、`max_accepted_age_us`、`last_remaining_us`、`last_coverage_gap_us`、`max_coverage_gap_us`、`coverage_gap_count`、`reference_order_rejections`、`late_rejected_count`。coverage_gap是下一次接受时刻超过上一条源期限的正差，属于名义覆盖统计，不是实测CAN间隔。`MC02_WheelControl`另有执行年龄、归零/到期和CAN批次计数。诊断保留内存，本版无逐COMMAND串口ACK，不扩大FULL_STATE。

## 9. FULL_STATE 与带宽约束

interface 3/5上传同一type=0x14、156字节载荷/182字节整帧，布局和C参考帧见[FULL_STATE说明](../下位机/RM_Ground_Template/Docs/full-state-wire.md)。包含body→world四元数、rpy、机体系gyro/accel/投影重力、四关节模型位置/速度、两轮模型速度、最后入CAN队列的轮力矩，以及epoch、年龄和有效位。原始CAN计数/温度等详细诊断保留内存。

FULL_STATE已是新模型坐标，**不再除减速比、不再加q_ref、不再做IMU轴变换**。模型状态字典应标记 `joint_coordinate_convention="dm_cw_m3508_ccw_v2"`，使用相配的策略。不要把payload的feedback.sequence当作COMMAND引用；引用的是公共帧头sequence。FULL_STATE帧头时间是反馈整理时间，CONTROL_STATUS是打包时间，按帧序号排序而非要求所有类型时间戳严格递增。

当前460800 8N1容量46080 B/s。100 Hz FULL_STATE=18200 B/s，加10 Hz状态580 B/s，正常总18780 B/s，约占40.8%。完整上行约3.95 ms、58字节COMMAND回传约1.26 ms；名义10 ms周期加往返线时约15.21 ms，低于源状态30 ms期限。事件、USB与任务调度仍会消耗余量，100 Hz是目标频率，不代表实物验收通过。

历史115200/50 Hz方案两段线时约20.83 ms，与20 ms周期及30 ms期限组合会产生名义空窗，因此本轮选择更快链路，未实施profile 4/60 ms备选。此前460800双USB短测实际为87 Hz，仍不能代替真实MCU100 Hz。按[实测表](../下位机/RM_Ground_Template/Docs/mcu-pi-test.md)先做TEST_ONLY，记录MCU本地引用年龄、覆盖gap、到期和CRC计数；软件模拟通过不能当作硬件闭环通过。

## 10. 验证与参考帧

- 下位机 `Scripts/check-joint-link.py`：角度展开、设零清零、等待参考、超时锁存、模式事件、ACK 及二进制字段检查。
- `Scripts/check-full-state.py`、`check-command-mailbox.py`、`check-uart-link.py`、`check-command-link.py`：完整布局/CRC、指令引用和时效、旧监视兼容、新profile交互、串口线时、错误恢复及STOP。
- `Scripts/check-baseline.py --host-tests`：真实六电机注册与反馈→角度处理调用链。
- `Scripts/check-remote.py`：旧 DBUS 解码、三档、掉线、FD/FE 次序与通知事件。
- [v2 十六进制参考帧](../下位机/RM_Ground_Template/Docs/link-v2-vectors.json)：由实际 C 打包器生成，另用 Python `struct` 和 `binascii.crc_hqx` 检查偏移、端序和两处 CRC。

上位机实现者首先用参考帧验证解码，不要修改旧训练冻结接口文件来绕过单位或版本不匹配。
