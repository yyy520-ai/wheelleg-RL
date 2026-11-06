# 首次轮RUN退出与CAN修正记录

## 2026-11-02 当前：两轮架空初步链路核对完成，最终OFF

右/左单轮探测分别110/88条RUN、约100.183/100.158 Hz；最大请求0.435180/0.347428 N·m时达到速度条件，活动峰值2.530305/2.121311 rad/s。两次均触发速度停止并正常STOP，新状态OFF、reason7、腿轮输出位0、CAN力矩历史0。用户确认左右均明显转动，正电流从输出轴看向电机均逆时针，正常停驱。**架空初步轮链路核对完成，尚未自由下地或进行平衡验收。** 这些N·m是命令/模型换算值，不能当成精确静摩擦或测得的力矩。

两轮手转均能完整一圈，右轮起转较费力，转起后感觉相近；未发现右轮装配干扰或卡线。最新探测目录`/home/robot/wheelleg/upper-probe-right-20261102`支持单轮选取、peak≤0.8，默认both/0.4；原策略RUN仍在`/home/robot/wheelleg/upper-run-20261102`。**最终保持OFF，串口已释放，没有下一次自动试跑；未改模型、重训或加入摩擦补偿。** 详情与原始统计见[轮探测报告](WHEEL_PROBE_20261102.md)。以下为此前低力矩/双轮探测等历史记录，不代表当前未通过。

## 2026-11-02 探测前记录：03小电流反馈已建立，尚未起转

canfix已由用户下载、重上电并重新标零，103920字节Flash与AXF匹配，本次启动`zero_epoch=1`，与下文首故障的epoch1属于不同上电周期。第三次低力矩RUN（03-current）写出272条请求，首末跨度2.708858秒、100.042 Hz；正常计时结束并主动STOP，随后新STATUS/FULL为OFF、`last_reason=7`、腿轮输出位0，CRC/帧头/解析错误0。`--seconds 3`含握手，并非完整3秒输出。

配套只读CMSIS-DAP采样共109点，其中21点`owned=1/state=2`；右/左提交电流码中位为[-471,416]，C620反馈原始电流码中位为[-481,423]，这些活动样本的原始转子rpm均0、反馈年龄0～1 ms。全程采样`tx_errors/expiry_zero_count/can_fault_stage=0`。首末`cycles/confirmed_batches`从1125/1125到1669/1668；正常STOP可能取消最后在途批次，**差1不能单独判为CAN失败**。采样非原子，间隔中位128.5 ms、最大366.1 ms，只用于多点趋势；反馈码不直接换算N·m，不据此推断逐帧峰值或精确电流跟踪。

结果支持小电流已经建立但仍未带动起转，与起转力矩不足或机械阻力一致；结合用户双下时起转需用点力，静摩擦是可能因素，尚未精确测量其阈值，也未完全排除其他故障。**该阶段机械响应与方向尚未通过。** 该阶段随后准备了有上限wheel-probe：0→0.4 N·m用1秒，保持0.3秒，轮速到2 rad/s停止；其后先执行一次双轮探测，再分别执行右/左单轮探测；最终结果见顶部报告。腿1.0 rad/s、Kp50/Kd0.8/±3.5 N·m、四PD＋两轮RL及30 ms源期限保持。

此前01/02各282条RUN、首末2.807891/2.808604秒、100.075/100.050 Hz，均正常STOP；01调试563批提交/563批确认、错误0。01用户漏看后明确要求02重试，02用户报告两轮无明显转动，每次仅5个活动FULL样本且轮速均0。它们说明短时传输/STOP通过，不能代替机械动作验收。

本次：[03 RUN](../outputs/robot-link/first-wheel-run-canfix-20261102-03-current.jsonl)、[只读电流采样](../outputs/robot-link/canfix-current-trace-20261102-01.jsonl)、[累计统计](../outputs/robot-link/canfix-wheel-run-summary.json)。此前：[01 RUN](../outputs/robot-link/first-wheel-run-canfix-20261102-01.jsonl)、[02 RUN](../outputs/robot-link/first-wheel-run-canfix-20261102-02.jsonl)、[01实板读取](../outputs/robot-link/first-wheel-run-canfix-20261102-01-debug.json)。首故障、修正与此前复测保留在下文。

02运行中5个轮速采样均为0；最终STOP/OFF后的左轮样本为-0.027266 rad/s，此时历史轮矩已0，不能据此确认RUN驱动响应。02全部282条请求的右/左力矩范围分别为[-0.150559,-0.119861]/[+0.097326,+0.135247] N·m。两次的CAN历史与推理耗时仅保留稀疏采样，详见统计摘要。

## canfix前：首次轮RUN故障背景

2026-11-02，机体固定、两轮悬空。用户换机载电池并给遥控充电后重新上电/设零，本次zero_epoch=1；与前一轮rate10测试的epoch2不是同次启动。

## 实物观察与上位机日志

用户修正观察为：已双下，两轮无动作；右后大腿动了一下，可能是退出使能后自然下坠，不能当作轮响应。

`outputs/robot-link/first-wheel-run-20261102-01.jsonl`记录了两条RUN，轮矩分别约`[-0.12002,+0.09546]`和`[-0.12652,+0.09501] N·m`。随后mode_epoch由3变4、OFF、last_reason=5（CAN_ERROR），上位机以`state_or_epoch_invalidated`停止发送并写出STOP，新STATUS/FULL确认腿轮输出关闭。此结果仅证明故障后停发/STOP写出及OFF状态观察，不证明STOP主动终止正常轮RUN，也没有轮方向或持续控制验收。

串口CRC/帧头/解析错误均0。`rejected=250`发生于重建握手前对旧会话帧的过滤，不是MCU拒绝250条轮命令。首条RUN在程序开始约2.174秒后，第二条相隔6.830ms；仅两帧算出的146.4Hz不构成稳态频率。`--seconds 3`当前限制整段服务时间，包含握手等待，不能当作实际输出持续3秒。

## 实板调试证据

通过现有Horco CMSIS-DAP，以`connect_mode=attach`读取，无复位/暂停/烧录/力矩写入；前后CPU均RUNNING。先读取103728字节Flash并与当前AXF完整比较一致，再使用map中的变量地址。原始结果保存在`outputs/robot-link/first-wheel-run-20261102-01-debug.json`。

| 实际变量 | 读取值 | 说明 |
|---|---:|---|
| HipControl.tx_errors | 0 | 腿控制器没有报告CAN发送错误 |
| HipControl.stop_reason | 1 / REMOTE | 腿随整体OFF退出 |
| WheelControl.cycles / starts / stops | 1 / 1 / 1 | 首批两轮命令成功提交后停止 |
| WheelControl.tx_errors / confirmed_batches | 1 / 0 | 首批发送完成检查失败 |
| WheelControl.stop_reason | 8 / CAN | 轮控制器触发CAN退出 |
| WheelTorque.tx_errors / blocked_requests / invalid_requests | 0 / 0 / 0 | 排除此次低层入队失败及授权/输入回退 |

因此可定位到首批轮CAN报文完成检查；首次未锁存TXBCF/PSR/ECR，尚不能区分仲裁取消、协议传输错误等具体硬件原因。

## 修正方案与限制

CAN1/2原配置为`AutoRetransmission=DISABLE`（DAR=1）。[ST的FDCAN参考说明](https://www.st.com/resource/en/reference_manual/dm00314099-stm32h742-stm32h743753-and-stm32h750-value-line-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)明确说明，在DAR模式下，仲裁失败或发送受干扰均可能使请求退出pending、TXBTO不置位、TXBCF置位。该外设机制与当前完成检查及实板现象吻合，但不是对本次具体总线事件的完整捕获。

- CAN1/2恢复正常自动重发，C代码与CubeMX `.ioc`同步；CAN3配置不变。
- 继续执行10ms CAN等待上限、30ms源期限及旧批次到期取消；不扩大力矩或放行无效状态。
- 在轮控制器中锁存失败阶段、轮索引、请求mask、TXBRP/TXBTO/TXBCF/PSR/ECR/HAL错误；在取消和零报文覆盖寄存器前保存，不增加串口协议字段。
- 同时修正独立的RemoteIO旧发送句柄问题：成功/失败完成后清理句柄，避免后续接管时取消同FIFO槽的新请求。此漏洞已离线复现，但实板HipControl.tx_errors=0，不将它当作本次轮退出根因。

轮执行定向检查覆盖短暂pending后成功、10ms等待超时、旧批次截止时间不被新UART请求续期、STOP/失效取消与失败现场保留。这组离线检查完成时尚待实物复测；其后两次短测结果已列于顶部，未关闭保护或放宽期限。

## 可下载产物

`下位机/RM_Ground_Template/MDK-ARM/Build/default/RM_Ground_Template_ground_test_canfix.hex`，SHA256 `B17FEDFBC58A66405F2DE826FBD79A4576B87B759A529626FFCC845075D6953A`。通用HEX/AXF及ground_test.hex同步，Keil当前工程F8下载即可；原rate10命名HEX、修改前AXF/map保留。Keil编译0错误/0警告；wheel控制定向检查、RemoteIO槽复用回归及现有遥控检查通过。腿入站姿1.0rad/s、Kp50/Kd0.8、±3.5N·m与源期限30ms保持。

用户已确认下载、重上电并重新标零，Flash匹配、三次RUN与只读电流采样结果见顶部。右/左单轮探测及架空响应/方向/STOP已完成，架空初步轮链路已确认，当前OFF且串口已释放，无后续自动试跑；若以后再报CAN错误，应直接读取锁存字段，不先重复试跑。
