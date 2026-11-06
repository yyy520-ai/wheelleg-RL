# 正式 RUN 上位机部署与现场状态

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

以下为首次部署时的历史记录，表格和“本轮未执行实体RUN”等描述均对应当时状态。

后续已同步 `--log-full-state` monitor逐帧日志开关，仍在同一目录，更新包20文件哈希核对通过。默认0.5秒摘要和RUN行为保持；逐帧日志接收时间是主机处理完整帧的时间，不是UART硬件到达时间。此次部署未打开串口或启动电机。

2026-11-02 已读取「了解项目历史对话 (2)」最新要求，补齐正式上位机RUN代码并部署。

- 独立目录：`/home/robot/wheelleg/upper-run-20261102`；部署包20个文件哈希全部核对一致。
- 采用profile5、460800、匹配策略和30 ms源期限；默认monitor，没有开机自启或后台RUN。
- 定向离线检查通过：完整报文/期限/epochs、RUN门控、无效反馈后锁存退出、正常退出STOP、部分RUN写失败后的STOP、monitor/test退出隔离。STOP生命周期使用内存假通道验证，未作为实物已停止的证明。
- 部署后仅做3秒monitor：252个FULL、26个STATUS、279个合法帧，CRC/帧头/解析错误0；RUN/TEST/STOP发送均0。

## 首次部署时的实物反馈（历史）

| 项目 | 值 |
|---|---:|
| 遥控在线 | 0 |
| 关节连续跟踪掩码 tracking_mask | 15 |
| 关节零点参考 reference_mask | 0 |
| 关节模型有效 hip_model_valid_mask | 0 |
| IMU有效 | 1 |
| 两轮模型反馈有效掩码 | 3 |
| FULL完整有效 | 0 |
| 腿/轮输出使能 | 0 / 0 |

说明四关节已有反馈，但本次尚未建立零点参考；不是串口丢失了关节数据。遥控也未在线，当前不具备发送正式控制请求的条件。

**本轮没有切换/烧录控制固件，没有执行实体RUN。** 下位机的纯通信锁仍保留。软件缺项“上位机RUN入口”已解决，现场仍需控制构建、遥控上线、竖直设零、扶持PD/轮方向和双下退出核对。

具体命令及顺序：[GROUND_TEST_RUNBOOK.md](GROUND_TEST_RUNBOOK.md)。日志：[run-preflight-20261102.jsonl](../outputs/robot-link/run-preflight-20261102.jsonl)，汇总：[run-preflight-20261102-summary.json](../outputs/robot-link/run-preflight-20261102-summary.json)。
