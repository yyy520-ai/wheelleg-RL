# 2026-11-02 正式下地上位机

这是四关节下位机PD＋两轮上位机RL的持续运行入口。软件发布与实际落地平衡验收分开：此前已完成架空响应、两轮正电流逆时针和STOP核对；尚未完成自由下地平衡验收。

当前发布为 `ground-20261102-gyrofix`。已修正训练与实机之间的三轴角速度坐标契约：MuJoCo 输出明确转换成真实 base_link 机体系；旧策略通过 spec 中固定的完整旋转矩阵适配到原训练惯性坐标，在缩放和裁剪之前执行。沿用旧网络权重，没有重新训练。ONNX 与 spec 同时升级为 v3，并校验坐标变换摘要；正式 RUN 拒绝旧 v2 策略，禁止回退到已知错误的输入链路。

保留逐帧FULL反馈和每条力矩命令的源帧引用，可对齐左右轮速、姿态、关节状态、请求力矩和反馈中的历史提交力矩。原始 gyro 日志仍是 base_link 机体系；完整适配矩阵和摘要记在 start.signal_contract。轮策略直接输出力矩，没有目标轮速，日志中的目标轮速明确为null；不能把0或历史力矩当成速度目标。

定向验证：196组多姿态/三轴/裁剪输入与旧训练观测及ONNX动作完全一致；±3°和±0.5 rad/s四组各3秒仿真通过。7061条旧实测命令可精确重放，修正后的单步力矩存在显著方向变化；这不是新实机闭环结果。本次仅部署、模型暖机和只读通信，保持停驱，尚待实物平衡复核。证据位于 `outputs/wheelleg-ppo/20261102-body-gyro-v3/validation.json`。

保留rearmfix对首次启轮资格丢失的修复：腿启用产生新事件时，尚未确认的RL_ENTER标志可能被合并重发；仅在同一已授权RL代次、首条RUN之前、参考和遥控持续有效且不含危险事件时，保留原有效FULL缓存。不会刷新反馈时间或延长30 ms期限，也不放宽OFF→RL、姿态/速度、故障及停止保护。原始发布目录和日志仍保留。

本次只改上位机，没有写入下位机目录。用户在另一个对话同步完成了下位机正式产物整理；只读核对确认其正式HEX与已实测canfix的SHA256一致，13个通信源码/串口配置文件与本轮开始时相同。沿用v2/profile5，460800 8N1，FULL目标100 Hz，源时间有效期30 ms，COMMAND/STOP格式、session、sequence、mode_epoch和zero_epoch不变。四关节站姿PD由原固件管理，目标0 rad、入站姿斜坡1.0 rad/s；上位机只发送两轮模型力矩。

## 启动与操作

树莓派发布目录：`/home/robot/wheelleg/upper-ground-20261102-gyrofix`。固定入口：`/home/robot/wheelleg/ground-current`。发布不安装开机自启，也不自动执行RUN。

只读检查（默认5秒，只握手/事件ACK，不发RUN或STOP）：

```bash
/home/robot/wheelleg/ground-current/check_ground.sh
```

正式运行（前台持续运行）：

```bash
/home/robot/wheelleg/ground-current/run_ground.sh
```

1. 每次电机重新上电仍按原流程竖直设零。保持遥控双下，启动程序。
2. 程序必须先观察同一会话下的新鲜OFF，再等待后续新代次RL；启动时遥控已经RL不会直接输出轮力矩。
3. 拨物理左下、右中。下位机独立执行腿PD；上位机等四腿接近站姿、低速稳定100 ms且反馈有效后开始两轮策略。
4. 正常双下退出本次输出，程序发送一次STOP并确认新的OFF后保持待机；再次OFF→RL可开始下一次。不要快速跳过双下，固件需要双下稳定至少50 ms重新准许进入。
5. Ctrl+C、SIGTERM或SSH挂断触发退出处理；只要已观察到腿PD/RL或尝试过轮RUN，会尝试STOP。通信故障时可能无法确认STOP到达，下位机原有轮期限归零仍负责超时停轮，腿由遥控双下退出。
6. CRC、失效反馈、会话/标零代次异常、推理/串口/日志错误等运行故障会停发、尝试STOP并退出。恢复后手动重新启动程序，再双下→RL；不自动重连恢复输出。

## 正式控制与探测的区别

- 当前策略契约：`wheelleg_balance_motor_directions_v3`，18维观测、2维动作，输出±2.8 N·m，最新有效FULL驱动约100 Hz；每帧最多推理/发送一次，保留原源序号和源时间，禁止重复旧动作续期。gyro 输入为 base_link，网络接收经过适配的 legacy_base_inertial 坐标；其余观测、动作方向及范围不变。
- 正式运行没有3秒测试时限，也没有探测版的0.8 N·m上限、2 rad/s停止条件或线性力矩波形。
- 起动前限值：四髋距0目标≤0.15 rad、髋速度≤0.5 rad/s、轮速≤1 rad/s、roll/pitch≤10°，保持100 ms。它是上位机首次启动门控，不能替代MCU未上传的PD目标过渡完成标志。
- 运行保护沿用训练环境的范围：roll/pitch超过20°或任一轮速超过100 rad/s时停驱。串口/有效性/期限保护继续保留。线上没有机体接地、相对地面位移等观测，不能复现训练中全部终止条件。
- 不使用这次探测的0.435/0.347 N·m作为固定摩擦补偿，也不自动放大策略动作。那些是特定试次达到速度门槛前后的命令值，不是独立测量的静摩擦。
- 现有策略是平衡策略，原协议没有遥控速度目标；本版不增加前进、转向目标字段。

## 发布与记录

`ground_config.json`固定串口和策略文件哈希。启动先完成模型校验与推理暖机，再打开UART。模型随发布目录保存在`policy/`，运行中不跟随其他策略软链接自动变化。

- ONNX SHA256：`3f0f71916c8b3963a79cadee2fd95f347dd00baf86e5dbda2d1b274494d94a8b`。
- spec SHA256：`0cdb6e368be51e3478d9fca740ffff77dc5c1fd08ecab186cd4af0aa69e89fca`。
- gyro 变换摘要：`51d58106c2d79f5450709d9648e05828f70838cecfd105aff465e558fd7b75be`。
- 正式日志：`logs/ground.jsonl`，单文件100 MiB、保留4个备份（共至多约500 MiB）；检查日志另用`check.jsonl`同样轮转。逐条保留约100 Hz FULL反馈和RUN命令，另保留5 Hz摘要、运行起止与STOP结果。记录收到的每个可解析FULL，包括同一批内被后帧覆盖的失效反馈；`processing_status`区分accepted/rejected/invalid/parser_batch_discarded，丢弃批不能用于控制。
- `start.signal_contract`说明字段语义：轮顺序右、左，速度rad/s（乘60/(2π)换算输出轴rpm）；策略目标为N·m力矩，目标轮速null；四关节最终目标为0 rad，MCU实时斜坡目标不在协议中，记为null。`command_sent`的session/reference_sequence/reference_sample_us与`full_state`的session/sequence/sample_time_us关联，禁止仅按记录先后把别帧速度配给命令。MCU与主机时钟未同步，时间差不能当成完整端到端延迟。
- `STOP packet_written`与`outputs_disabled_observed`分开记录。profile5没有逐命令接收ACK，写出次数、CAN历史力矩不能冒充电机实测力矩或逐条执行确认。
- 同一发布目录的检查/正式进程互斥，Linux UART也保持独占打开；不同时运行旧上位机、探测程序或其他串口监控。

入口源码：`robot_link/ground_control.py`；控制循环：`robot_link/ground_runtime.py`；定向离线验收：`python -m robot_link.check_ground`。发布包由`python -m robot_link.make_ground_bundle`生成，包含逐文件SHA256清单，不包含下位机改动。
