# 下地前：正式上位机 RUN 与现场核对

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

正式合同保持profile5 / 460800 / 100 Hz反馈驱动 / 30 ms源期限；[下位机操作表](../下位机/RM_Ground_Template/Docs/mcu-ground-test.md)。

通信与真实策略时序此前已验证：993/993请求接受、MCU接收约100.09 Hz、含首次推理的源年龄最大14 ms。性能测试使用profile6，并不替代以下有效反馈和执行器核对。

## 已补齐的上位机功能

- RUN必须给出匹配的正式策略；只允许profile5、460800、motor-directions-v2、100 Hz、2.8 N·m。默认仍为monitor，默认串口参数更新为460800/profile5。
- 先完成模型加载和一次不发送的推理暖机。每个最新有效FULL最多一次推理/请求；保留原帧头sequence/time及epochs，不重复发送旧动作续期。
- 要求遥控在线且RL、四关节参考/位置/速度/模型有效掩码均15、轮与历史力矩掩码3、完整反馈与IMU有效、来源年龄合格、无故障、无设零过程，且**FULL腿输出bit2=1**。不要求轮输出bit3已开启，否则无法首次启动。
- 推理后重新处理串口输入并检查状态、时效。开始发送RUN后发生CRC/会话/epochs/反馈/时效失效即锁存退出，不在恢复后自动重入。
- RUN计时结束、Ctrl+C或异常退出时发送零力矩STOP，最多等250 ms观察新的STATUS OFF和FULL腿轮输出位0。日志分别记录写出成功与观察到停止；串口断开时不能声称STOP已到达，MCU源期限仍负责轮超时归零，腿PD需遥控退出。
- monitor/shadow/test退出不会额外STOP。`--mode stop`是显式停止，也会退出独立腿PD。

profile5没有逐请求正式回报。`command_run`表示上位机完成写入的RUN数量，`wheel_output_seen`表示观察到FULL轮输出位，`previous_wheel_torque_nm`是CAN成功提交历史；三者都不是电机测量力矩。PD的`target_reached`未在线上传，是否满足执行门槛由MCU决定。

## 部署与命令

新独立目录：`/home/robot/wheelleg/upper-run-20261102`。原纯通信/推理测试目录保留；没有设置开机自启，也没有后台启动RUN。

只读查看反馈：

```bash
cd /home/robot/wheelleg/upper-run-20261102
/home/robot/wheelleg/.venv/bin/python -m robot_link.upper_v2 \
  --serial /dev/ttyUSB0 --mode monitor --seconds 5 --log logs/preflight.jsonl
```

**以下RUN命令是后续恢复轮响应核对时的操作参考，会输出轮力矩；只读电流采样及双轮、右/左单轮探测已完成，架空初步轮链路已确认，当前OFF且串口已释放，无后续自动试跑；不执行下列策略RUN命令。**

```bash
cd /home/robot/wheelleg/upper-run-20261102
/home/robot/wheelleg/.venv/bin/python -m robot_link.upper_v2 \
  --serial /dev/ttyUSB0 --mode run \
  --policy-dir /home/robot/wheelleg/current-policy \
  --seconds 3 --log logs/first-supported-run.jsonl
```

程序退出会尝试STOP。再次运行需要遥控双下再重新入RL。独立STOP命令（先关闭其他占串口程序）：

```bash
/home/robot/wheelleg/.venv/bin/python -m robot_link.upper_v2 \
  --serial /dev/ttyUSB0 --mode stop --seconds 2 --log logs/explicit-stop.jsonl
```

## 现场流程参考与剩余验收

canfix已下载、重新标零并完成三次短RUN/STOP及只读电流采样；两轮实际响应、正方向和STOP现已确认，剩余自由下地/平衡验收未开展。双轮及右/左单轮有上限探测已完成，架空初步轮链路已确认，当前OFF且串口已释放，无后续自动试跑，不继续策略RUN或加力矩。以下为之后复位或恢复动作核对时的流程；保持机体固定、两轮悬空，该流程不验证落地平衡。短测monitor可增加 `--log-full-state` 保存每个100Hz FULL，控制台仍每0.5秒摘要；该开关只允许monitor。以下烧录/标定步骤在复位后重新执行。

1. 烧录已生成的**控制构建 `RM_Ground_Template_ground_test_canfix.hex`**，位置为 `E:\RL\下位机\RM_Ground_Template\MDK-ARM\Build\default`。Keil目标已显式设置 `MC02_COMM_TEST_ONLY=0`；头文件未覆盖时的回退值1不影响该控制构建。原`RM_Ground_Template_comm_test.hex`原样保留，profile5握手本身不能区分这两种构建。
2. 保持机体扶持、遥控双下（OFF）至少50 ms，将四个大腿摆到约定竖直参考。左中右下进入ZERO，完成后回双下。`zero_state=4`仅表示设零报文已发完，不能当作参考已有效。
3. monitor中确认 `reference_mask=15`、`hip_model_valid_mask=15`、其他关节掩码15、轮掩码3、`FULL.flags bit1=1`（完整有效）、无故障/zero_wait。新竖直参考模型角约为 `[-1.40138,+0.92309,-0.92309,+1.40138] rad`，并非站姿0。电机重启后重新标定。
4. 扶持或固定架空状态下左下右中进入RL，核对四关节趋向模型0的站姿。rate10腿PD仍由遥控独立启动，目标斜坡为1.0 rad/s，从竖直参考到站姿最长约1.40秒；观察约5秒并回双下。`target_reached`只表示斜坡完成，不等于实测腿姿收敛。monitor退出不会停腿，双下会退出。
5. 腿PD与姿态核对后，在机械检查完成且明确恢复动作核对后，扶持运行上面的限时RUN，观察轮方向/响应及FULL轮输出位；核对双下立即退出、程序结束STOP后的状态。关节正方向为输出轴看向电机顺时针，轮3508为逆时针；上下位机统一模型sign=+1。

只有这些实物核对完成后才进入自由下地。无法仅通过上位机代码补齐“摆腿、硬件设零与实际转向”结果；本轮不伪造有效标志，也不把此前TEST_ONLY性能通过写成动作验收通过。

## 给下位机对话的交接

无需更改现有RUN/STOP报文或30 ms期限。下位机控制版已实际运行，参考和腿方向/退出已核对；当前canfix沿用已核对的rate10腿参数，架空表现更顺畅。该参数只控制入站姿过程，不改变当前100Hz两轮策略或固定站姿PD；未来关节RL需另定动作语义并匹配训练约束。profile5尚无逐条RUN接受/执行回报，不能把上位机写出计数当作执行确认。

本地定向校验：`python -m robot_link.check_full_v2` 和 `python -m robot_link.check_run_v2`。检查使用离线假通道/反馈，不驱动设备。部署包 `outputs/upper-run-20261102.zip` 含文件哈希清单。
