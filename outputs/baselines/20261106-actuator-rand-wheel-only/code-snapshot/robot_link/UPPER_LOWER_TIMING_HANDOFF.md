# 上下位机交接：460800、100 Hz与源状态期限

## 2026-11-02 当前：正式常驻上位机已部署，仅check-only通过

固定正式入口为`/home/robot/wheelleg/ground-current/run_ground.sh`，指向`/home/robot/wheelleg/upper-ground-20261102`。23个发布文件哈希、真实ONNX校验/暖机及Pi离线`check_ground`均通过；发布包SHA256为`26014e92de5d13bc597c4d4219ab70ff3d31e5db12a30fac6ad6c3ba0f7b7529`。启动命令、状态机与部署说明见[正式上位机发布说明](GROUND_RELEASE_20261102.md)。

唯一一次5秒check-only收到496个FULL、50个STATUS、547个合法帧，CRC/帧头/partial错误均0；链路检查期间RUN/TEST/STOP/策略推理计数均0，`fault=false`、`exit_reason=check_complete`。结束时MCU为OFF、`mode_epoch=20/zero_epoch=1`，参考及hip_model掩码15、wheel_model掩码3，无fault，遥控离线、腿轮输出0。**新的正式RUN入口从未启动，尚未完成自由下地或平衡验收；没有自动试跑。** 此前架空两轮响应、正向逆时针与STOP结果保留为历史验收。

正式版保留四关节PD＋两轮原策略RL、profile5/460800/100 Hz反馈驱动、30 ms源期限和±2.8 N·m；正常OFF→新RL可多次运行，故障停发并STOP后退出，需手动重启。已去除探测专用时限/幅值/速度限制，保留训练范围20°/100 rad/s保护与启动稳定门控，未增加未经标定的摩擦补偿。

此次正式上位机发布未改写下位机目录。用户授权的并行下位机对话已整理正式默认配置，其ground.hex与canfix的SHA256相同；核对的13个通信文件及上位机`protocol.py/protocol_v2.py`保持不变。下位机头文件默认配置、文档和测试等由该并行对话更新。以下为正式常驻版本部署前的测试/入口历史；当前操作以顶部发布说明为准。

## 2026-11-02 历史：正式常驻版本部署前，两轮架空初步链路核对完成

右/左单轮探测分别110/88条RUN、约100.183/100.158 Hz；最大请求0.435180/0.347428 N·m时达到速度条件，活动峰值2.530305/2.121311 rad/s。两次均触发速度停止并正常STOP，新状态OFF、reason7、腿轮输出位0、CAN力矩历史0。用户确认左右均明显转动，正电流从输出轴看向电机均逆时针，正常停驱。**架空初步轮链路核对完成，尚未自由下地或进行平衡验收。** 这些N·m是命令/模型换算值，不能当成精确静摩擦或测得的力矩。

两轮手转均能完整一圈，右轮起转较费力，转起后感觉相近；未发现右轮装配干扰或卡线。最新探测目录`/home/robot/wheelleg/upper-probe-right-20261102`支持单轮选取、peak≤0.8，默认both/0.4；原策略RUN仍在`/home/robot/wheelleg/upper-run-20261102`。**最终保持OFF，串口已释放，没有下一次自动试跑；未改模型、重训或加入摩擦补偿。** 详情与原始统计见[轮探测报告](WHEEL_PROBE_20261102.md)。以下为此前低力矩/双轮探测等历史记录，不代表当前未通过。

## 2026-11-02 探测前记录：03小电流反馈已建立，尚未起转

canfix已由用户下载、重上电并重新标零，103920字节Flash与AXF匹配，本次启动`zero_epoch=1`。第三次低力矩RUN（03-current）写出272条请求，首末跨度2.708858秒、100.042 Hz；正常计时结束并主动STOP，随后新STATUS/FULL为OFF、`last_reason=7`、腿轮输出位0，CRC/帧头/解析错误0。`--seconds 3`含握手，并非完整3秒输出。

配套只读CMSIS-DAP采样共109点，其中21点`owned=1/state=2`；右/左提交电流码中位为[-471,416]，C620反馈原始电流码中位为[-481,423]，这些活动样本的原始转子rpm均0、反馈年龄0～1 ms。全程采样`tx_errors/expiry_zero_count/can_fault_stage=0`。首末`cycles/confirmed_batches`从1125/1125到1669/1668；正常STOP可能取消最后在途批次，**差1不能单独判为CAN失败**。采样非原子，间隔中位128.5 ms、最大366.1 ms，只用于多点趋势；反馈码不直接换算N·m，不据此推断逐帧峰值或精确电流跟踪。

结果支持小电流已经建立但仍未带动起转，与起转力矩不足或机械阻力一致；结合用户双下时起转需用点力，静摩擦是可能因素，尚未精确测量其阈值，也未完全排除其他故障。**该阶段机械响应与方向尚未通过。** 该阶段随后准备了有上限wheel-probe：0→0.4 N·m用1秒，保持0.3秒，轮速到2 rad/s停止；其后先执行一次双轮探测，再分别执行右/左单轮探测；最终结果见顶部报告。腿1.0 rad/s、Kp50/Kd0.8/±3.5 N·m、四PD＋两轮RL及30 ms源期限保持。

此前01/02各282条RUN、首末2.807891/2.808604秒、100.075/100.050 Hz，均正常STOP；01调试563批提交/563批确认、错误0。01用户漏看后明确要求02重试，02用户报告两轮无明显转动，每次仅5个活动FULL样本且轮速均0。它们说明短时传输/STOP通过，不能代替机械动作验收。

本次：[03 RUN](../outputs/robot-link/first-wheel-run-canfix-20261102-03-current.jsonl)、[只读电流采样](../outputs/robot-link/canfix-current-trace-20261102-01.jsonl)、[累计统计](../outputs/robot-link/canfix-wheel-run-summary.json)。此前：[01 RUN](../outputs/robot-link/first-wheel-run-canfix-20261102-01.jsonl)、[02 RUN](../outputs/robot-link/first-wheel-run-canfix-20261102-02.jsonl)、[01实板读取](../outputs/robot-link/first-wheel-run-canfix-20261102-01-debug.json)。详细过程见[CAN记录](FIRST_WHEEL_RUN_CAN_20261102.md)。

以下为canfix复测之前的历史记录；其中未烧录、未RUN或STOP未验收均指当时状态，当前以顶部为准。

**2026-11-02 首次轮RUN记录（修正前）：CAN_ERROR提前退出，未完成3秒性能或轮方向验收。** 换机载电池、遥控充电并重上电后重新ZERO，本轮 `zero_epoch=1`；以下rate10复测epoch2属于旧上电周期。用户确认机体固定、双轮悬空自由转动，腿PD入站姿后实际只发2条RUN：右/左约 `[-0.1200,+0.09546]`、`[-0.1265,+0.09501] N·m`。MCU随后 `mode_epoch=3→4/OFF`、`last_reason=5(CAN_ERROR)`；上位机 `state_or_epoch_invalidated` 锁存停发并写STOP，之后新状态确认OFF、腿轮输出位0、历史轮矩与轮速0。

用户修正观察为“两轮无动作，右后大腿动一下”，该腿动作可能是失能自然回落，不能记成轮响应；当时已双下。`wheel_output_seen=false`。STOP写成功与新OFF观察仅验证故障退出后的处理，**不等于主动STOP停止正常RUN已验收**。CRC/帧头/解析错误均0，`rejected=250`是握手前旧会话帧被上位机过滤，并非MCU拒绝250条RUN；146.4 Hz只由2帧间隔算出，没有稳定频率意义。首次记录时尚未修代码、未重试，CAN路径待查；后续调试与修正见顶部。详见[现场记录](GROUND_TEST_PROGRESS_20261102.md)与[原始日志](../outputs/robot-link/first-wheel-run-20261102-01.jsonl)。

以下rate10及更早交接是本轮换电重启/首次轮RUN之前的历史状态；该阶段情况以上述首故障记录为准；当前情况见本页顶部。

**2026-11-02 历史交接（canfix前）：rate10已通过Keil烧录并重上电，ZERO后 `zero_epoch=2`，13段架空PD复测完成。** 用户反馈更顺畅、无明显过冲、双下正常退出。活动段参考/关节掩码15、FULL有效、RC始终在线、无故障；17960个FULL全部接受，100.001 Hz、CRC0。首段共同运动速度约0.993～0.996 rad/s，最长关节在1.41秒进入±0.02 rad；未采样到q过零，最大收敛回摆0.001947 rad（约0.112°）。详见[rate10分析](../outputs/robot-link/ground-rate10-summary.json)；角度为电机侧编码器按减速比换算值。

当前保留原线性 `MC02_HIP_TARGET_RATE_RAD_S=1.0` rad/s、Kp50/Kd0.8/输出端±3.5 Nm。当时源码、通用HEX与实板一致；已烧录产物 `RM_Ground_Template_ground_test_rate10.hex`，SHA256 `48C0E6B81CD32DFC10DD6B215DEC5767AB97ADB7F97AF0F10BFC7F3F16FD09F1`。Keil 0错误/0警告、实际adapter定向检查通过，rate06产物保留。

该slew是入站姿目标过渡速度，不是电机速度上限或RL更新速率。当前四关节PD＋两轮RL结构保持；未来若加入关节RL动作，需另行定义动作接口并匹配训练。上位机正式 `upper_v2 --mode run` 与逐帧monitor已部署至 `/home/robot/wheelleg/upper-run-20261102`，正式执行合同保持profile5/460800/100 Hz/30 ms源期限，匹配策略并受完整参考/反馈与腿PD使能门控。monitor已自然运行180秒结束并释放串口，最终输出关闭后1.82秒遥控才离线，epoch30始终OFF。当时尚未执行轮RUN或完成UART STOP实物验收，正在确认轮悬空及遥控恢复的现场条件。当前现场结果见[现场记录](GROUND_TEST_PROGRESS_20261102.md)，操作与分工见[GROUND_TEST_RUNBOOK.md](GROUND_TEST_RUNBOOK.md)。本节及下文为历史进展，当前状态见本页顶部与现场记录。

**2026-11-02 已追加真实策略推理短测：** 993推理/993请求/993正式回报全部接受，MCU接收控制请求100.091 Hz；常规观测构建＋推理中位0.216 ms、最大0.349 ms，首次5.678 ms。含推理的MCU源年龄最大14 ms，30 ms期限仍有余量，缺报/拒绝/CRC/连续期限空窗均0。腿轮全程禁输出，全部FULL仍因腿未标定而无效，只作TEST_ONLY性能测量。入口 `python -m robot_link.policy_comm_test`，详情：[POLICY_COMM_TEST_20261102.md](POLICY_COMM_TEST_20261102.md)。

**2026-11-02 真实 MCU↔Pi 纯通信短测已通过。** 用户烧录测试版并重新上电后，460800/profile6 下 10 秒内 980 请求/980 正式回报全部接受；源时间统计 100.020 Hz，MCU 源年龄 7～9 ms，Pi RTT p50 6.007 ms/p95 9.303 ms/max 9.409 ms，两端 CRC、缺报、拒绝、回报溢出、测试租约中断均为0。腿/轮/STATUS 输出使能全程为0。30 ms 源期限保留，相邻请求覆盖余量最小9 ms。本次不含策略推理或电机闭环。详细报告：[MCU_PI_COMM_TEST_20261102.md](MCU_PI_COMM_TEST_20261102.md)。

**最新交接已改为纯通信测试：下位机禁腿/轮输出，新增profile6与逐请求COMMAND_REPORT 0x21；没有扩大30 ms源期限。无需RC/设零/有效传感器，Pi按[新操作表](../下位机/RM_Ground_Template/Docs/mcu-pi-test.md)运行独立comm_test_client.py，或依[回报协议](../下位机/RM_Ground_Template/Docs/comm-test-wire.md)修改上位机。以下保留此前profile5选型与历史测量，不作为当前动作测试指令。**

2026-11-02更新：下位机已完成首选 **460800 8N1 / interface 5 / FULL_STATE 100 Hz / 源状态期限1～30 ms**，并实现受门控的两轮周期RUN。profile 2/3原语义保留，物理口统一460800；profile 4/60 ms备选未实施。上位机production仍无RUN入口，本轮未修改上位机代码、未烧录或实物测试。实际联调按[MCU与Pi实测表](../下位机/RM_Ground_Template/Docs/mcu-pi-test.md)先运行TEST_ONLY。以下双USB测量来自2026-11-01历史短测，不是本轮真实MCU验收。

## 最新首选：460800、100 Hz、保留30 ms

用户提出提高波特率后，追加两次各2秒的现有双CH340线路短测。当前首选已改为**460800 8N1、完整反馈目标100 Hz、源状态+30 ms到期**。下文115200/50 Hz的interface 4分离期限方案降为备选，不需要同时实施。

| 波特率 | 目标/实际反馈Hz | 完整反馈及TEST回传 | PC回环中位/最大ms | 30 ms内 | 两端CRC错误 |
|---|---|---|---|---|---|
| 115200 | 50 / 46 | 92 / 92 | 36.872 / 65.703 | 25/92 | 0 |
| 230400 | 100 / 69.5 | 139 / 139 | 25.309 / 27.538 | 139/139 | 0 |
| 460800 | 100 / 87 | 174 / 174 | 9.880 / 20.286 | 174/174 | 0 |

460800回环P95为10.226 ms，PC写调用最大3.166 ms；理论完整上行3.9497 ms、命令回传1.2587 ms，合计5.2083 ms。100 Hz完整反馈加10 Hz状态上行占用约40.8%，名义覆盖需要10+5.2083=15.2083 ms，给30 ms期限留下约14.79 ms处理/排队余量。

这仍是电脑模拟MCU的物理串口测试，实际发送87 Hz，**尚未证明真实MCU下100 Hz连续输出成立**。PC记录中相邻命令覆盖有3次小空窗，最大0.393 ms；230400则有138次，最大18.207 ms。它们包含Windows USB及读取调度，不可直接冒充MCU端期限统计。上位机未因短测通过而增加RUN入口，也不宣称长期无误码。

### 下位机已完成的首选方案

1. UART10（PE3 TX/PE2 RX）的初始化和生成配置已同步为460800 8N1。上位机默认仍115200/profile 3，因此新固件必须显式使用 `--baud 460800 --profile 5`。
2. 合法HELLO_ACK新增 **`(2,1,5,100,2.8)`**。基线HELLO仍为 `(1,1,2,100,2.8)`；mode=1是保留兼容字段，不赋予输出权。实际轮授权来自profile 5的COMMAND.mode=RUN（2）及本地条件。
3. profile 5完整帧10 ms、CONTROL_STATUS 100 ms，事件优先、错过周期跳过。profile 3仍50 Hz；profile 2仍100 Hz关节监视。全部使用当前物理460800，选择profile不自动改波特率。
4. **源状态起算1～30 ms语义不变**。增加严格引用顺序：新引用frame sequence按模差递增且sample时间严格递增；重复/较旧引用拒绝reason15，不通过新COMMAND序号或TTL续租。普通解析错误不重置排序，真实session/epochs改变才重建。
5. 两轮周期执行已接入，每5 ms提交右CAN2、左CAN1；只允许profile 5有效RUN、本地遥控/反馈/epochs有效且关节PD RUNNING、target_reached。后者仅为目标斜坡到0，不等于实测腿姿收敛。TEST_ONLY永不执行，因此当前实测程序仍保持轮零电流。
6. 待发CAN批次保留原expires，不能被新邮箱命令续期。到期/STOP/失效在下一次底盘Poll取消旧轮请求、两轮归零；普通到期保留独立腿PD。STOP、轮CAN失败或严重调度失败退出RL，之后须双下重新入档。

新固件上位机TEST_ONLY命令（具体步骤与判据见实测表）：

```bash
cd /home/robot/wheelleg/upper-v2-20261101
~/wheelleg/.venv/bin/python -m robot_link.upper_v2 --serial /dev/ttyUSB0 --baud 460800 --profile 5 --mode test --policy-dir /home/robot/wheelleg/current-policy --seconds 10 --log logs/mc02-fast-test.jsonl
```

报告为`E:/RL/outputs/robot-link/full-v2-230400.json`、`full-v2-460800.json`及同名`.jsonl`接收日志。921600此前出现过CRC错误，本轮没有重新使用。

## 历史备选：115200 / profile 4 / 60 ms，未实施

本节保留历史115200方案的推导，不是当前固件配置。11520是115200 8N1的单方向字节容量B/s。该配置下182字节完整帧50 Hz不能通过重复同一快照推理两次变成100 Hz反馈。

| 项目 | 115200、8N1 |
|---|---:|
| FULL_STATE 182字节上线 | 15.7986 ms |
| COMMAND 58字节回传 | 5.0347 ms |
| 两段线时合计，不含处理及USB | 20.8333 ms |
| FULL_STATE目标间隔 | 20 ms |
| 源状态起算30 ms到期，理想接收后余量 | 9.1667 ms |
| 下一命令到达所需覆盖时间（理想） | 40.8333 ms |
| 30 ms到期造成的理想空窗 | 10.8333 ms/周期 |

因此，**30 ms作为从源状态起算的总输出期限不适合当时115200/50 Hz链路的连续轮输出**。当时曾考虑将接收年龄与输出期限分开，而不是从接收时重新起算30 ms；当前选择的460800/profile 5保持原30 ms语义。

历史备选曾提出interface 4：**接收引用年龄严格小于30 ms，输出绝对期限为源状态时间+最多60 ms**。预算为20 ms周期+30 ms接收上限+10 ms调度余量。当前已选择更快的profile 5，这项60 ms合同未在下位机实施；它也不是已经完成控制稳定性验证的结论。

interface 3仍按1～30 ms处理，不能静默发送TTL=60，也不开放轮执行。当前profile 5目标100 Hz与策略频率一致，真实链路表现仍需实测。230400历史测试结果见上表；本轮选择460800而非230400。

## 上位机已完成

- `python -m robot_link.upper_v2`默认interface 3、115200、monitor；`--profile 2`保留旧角度监视。
- 新固件明确使用 `--baud 460800 --profile 5`，本轮没有更改上述默认值；忘记波特率参数将无法与新MCU握手。
- 解析156字节FULL_STATE，按C生成参考帧核对；直接使用模型角、模型速度及机体系IMU，**不再加q_ref、不再除减速比、不再转IMU轴**。
- CONTROL_STATUS允许last_reason=7（上位机STOP）。output_enabled=1可由本地关节PD产生，不再当作轮RUN或协议故障。
- `--mode shadow --policy-dir ...`只推理；`--mode test`生成mode=1 TEST_ONLY命令，无策略目录时发送零力矩，有目录时发送实际策略输出供邮箱核对。本程序不提供RUN选项。
- COMMAND原样引用FULL_STATE**公共帧头**sequence和timestamp_us，以及匹配的mode_epoch/zero_epoch；不引用feedback_sequence，不改源时间，不用新COMMAND序号延长旧动作。
- 批量帧只处理最新有效观测；每个观测最多一次推理/请求。模式、零点、会话、坏CRC、无效输入改变时清缓存；推理后检查是否已有新串口数据，避免发送已过渡状态的结果。
- `--mode stop`为显式STOP，可停止独立关节PD并要求遥控重新入档；不会因关闭monitor/test程序自动向实物发送STOP。TEST_ONLY邮箱本身按期限失效。
- 热路径不逐帧打印/flush，日志每0.5秒汇总；无100 Hz重复定时发送和无限推理队列。
- `--profile 4`明确请求新的60 ms合同；当前固件不支持，应拒绝握手。上位机不会降级后继续发送60 ms。

上位机只计算`快照到打包年龄 + 串口线时 + 本地等待/推理 + 待发送线时`这一**年龄下界**，已知必超30 ms时不发命令。USB及未知队列延迟未被这个下界覆盖。不能用Pi时钟减MCU时钟；真正是否在30 ms内到达，必须由下位机同一扩展时钟裁决。没有逐COMMAND回执时，上位机发出不等于下位机接受，更不等于CAN执行。

## 当前期限与实机诊断

profile 3/5都要求 `1<=ttl<=30` 且 `sample<=now<sample+ttl*1000`；expires始终为源状态加TTL，恰等于截止时失效。当前本地IMU20 ms、关节/轮50 ms等反馈门槛不放宽。已接受引用严格递增，重复引用不能续租；STOP仍保留当前session、新序号及有限零力矩校验，但忽略旧引用/TTL/epochs，并跨重连锁存直到底盘消费。

Watch `MC02_Command`：接受/拒绝/expired计数，`last_reference_age_us`、`last_accepted_age_us`、`max_accepted_age_us`、`last_remaining_us`、`last_coverage_gap_us`、`max_coverage_gap_us`、`coverage_gap_count`、`reference_order_rejections`、`late_rejected_count`。coverage_gap是两次接受间的名义源期限覆盖空窗，不等于实际CAN执行间隔。`MC02_WheelControl`另记录执行年龄、remaining、零批次、expiry_zero_count及CAN错误。诊断未加入高频帧，不能仅凭上位机发送计数认定MCU已经接受或执行。

最少软件检查包括profile 4拒绝握手、TTL60拒绝、29.999 ms接受/30 ms拒绝、重复/倒序引用不能续租、STOP、epochs变化及旧CAN批次独立到期。真实MCU还须按实测表记录100 Hz实际帧率、接收年龄和期限计数；主机模拟100 Hz通过不等于硬件通过。

## 运行路径

树莓派程序位于`/home/robot/wheelleg/upper-v2-20261101`，策略位于`/home/robot/wheelleg/current-policy`。

```bash
cd /home/robot/wheelleg/upper-v2-20261101
# 新固件完整观测；只监视
~/wheelleg/.venv/bin/python -m robot_link.upper_v2 --serial /dev/ttyUSB0 --baud 460800 --profile 5
# 影子推理；不发送COMMAND
~/wheelleg/.venv/bin/python -m robot_link.upper_v2 --serial /dev/ttyUSB0 --baud 460800 --profile 5 --mode shadow --policy-dir /home/robot/wheelleg/current-policy
# TEST_ONLY；永不执行轮力矩
~/wheelleg/.venv/bin/python -m robot_link.upper_v2 --serial /dev/ttyUSB0 --baud 460800 --profile 5 --mode test --policy-dir /home/robot/wheelleg/current-policy
```

## 历史115200短测结果与当前下一步

使用电脑COM9与Pi /dev/ttyUSB0的现有双CH340线路，在115200下运行2秒、目标50 Hz：实际46 Hz，FULL_STATE发送92/接收92，实际新策略推理92次，TEST_ONLY回传92，状态ACK19，两端CRC/解析错误均0。源快照生成到PC收到COMMAND的同机时钟年龄最小25.559 ms、中位36.872 ms、P95 38.148 ms、最大65.703 ms；按PC模拟接收时刻判定，30 ms内25条、超时67条。

此结果只说明物理线路及完整报文/推理流程已打通，**未通过30 ms时效验收，不能算实机闭环通过**。测试含Windows USB发送、读取和调度，不是真实MCU接收时间；它既不能证明MCU也超时同样次数，也不能证明直连MCU就一定够快。60 ms也不能作为“让测试通过”的放宽：新接口仍须拒绝接收时已满30 ms的旧引用。

当前下一步改为真实MCU→Pi **460800/profile 5 TEST_ONLY**，记录MCU本地接收年龄及100 Hz实际帧率，轮保持零电流；若仍超30 ms，先分析真实排队/调度，不能通过重复旧状态、修改源时间戳或延长旧动作掩盖。执行顺序与保存项目见实测表。

历史记录：`E:/RL/outputs/robot-link/full-v2-uart-50hz.json`及`pi-full-v2-uart-50hz.jsonl`。先前`full-v2-uart-timing.json`仅54条的较低频试跑因模拟器重复计入写入时间，不能作为50 Hz验收。profile 4仍为未实施备选，本轮不需要同步它。
